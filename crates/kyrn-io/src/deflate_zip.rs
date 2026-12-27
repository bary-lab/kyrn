//! Zero-dependency CRC32, Adler32, RFC-1950/1951 zlib/DEFLATE compressor, and OPC ZIP builder
//! (used by 3MF export and pure-Rust PNG encoder).

/// Standard IEEE 802.3 CRC32 (used by ZIP and PNG).
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Standard Adler-32 checksum (RFC 1950 zlib trailer).
pub fn adler32(data: &[u8]) -> u32 {
    const MOD: u32 = 65521;
    let mut s1: u32 = 1;
    let mut s2: u32 = 0;
    for &b in data {
        s1 = (s1 + b as u32) % MOD;
        s2 = (s2 + s1) % MOD;
    }
    (s2 << 16) | s1
}

/// Bit-writer (LSB-first per RFC 1951 DEFLATE).
struct BitWriter {
    buf: Vec<u8>,
    acc: u32,
    nbits: u8,
}

impl BitWriter {
    fn new(cap: usize) -> Self {
        Self {
            buf: Vec::with_capacity(cap),
            acc: 0,
            nbits: 0,
        }
    }

    #[inline]
    fn write_bits(&mut self, val: u32, count: u8) {
        self.acc |= val << self.nbits;
        self.nbits += count;
        while self.nbits >= 8 {
            self.buf.push((self.acc & 0xFF) as u8);
            self.acc >>= 8;
            self.nbits -= 8;
        }
    }

    #[inline]
    fn write_huff(&mut self, code: u32, len: u8) {
        // Huffman codes are transmitted MSB-first in DEFLATE!
        let mut rev = 0u32;
        for i in 0..len {
            rev = (rev << 1) | ((code >> i) & 1);
        }
        self.write_bits(rev, len);
    }

    fn finish(mut self) -> Vec<u8> {
        if self.nbits > 0 {
            self.buf.push((self.acc & 0xFF) as u8);
        }
        self.buf
    }
}

fn write_fixed_lit(bw: &mut BitWriter, sym: u16) {
    if sym <= 143 {
        bw.write_huff(0b0011_0000 + sym as u32, 8);
    } else if sym <= 255 {
        bw.write_huff(0b1_1001_0000 + (sym - 144) as u32, 9);
    } else if sym <= 279 {
        bw.write_huff((sym - 256) as u32, 7);
    } else {
        bw.write_huff(0b1100_0000 + (sym - 280) as u32, 8);
    }
}

/// Length base & extra-bits table for DEFLATE symbols 257..=285.
const LEN_TABLE: [(u16, u8, u16); 29] = [
    (257, 0, 3), (258, 0, 4), (259, 0, 5), (260, 0, 6), (261, 0, 7),
    (262, 0, 8), (263, 0, 9), (264, 0, 10), (265, 1, 11), (266, 1, 13),
    (267, 1, 15), (268, 1, 17), (269, 2, 19), (270, 2, 23), (271, 2, 27),
    (272, 2, 31), (273, 3, 35), (274, 3, 43), (275, 3, 51), (276, 3, 59),
    (277, 4, 67), (278, 4, 83), (279, 4, 99), (280, 4, 115), (281, 5, 131),
    (282, 5, 163), (283, 5, 195), (284, 5, 227), (285, 0, 258),
];

/// Distance base & extra-bits table for DEFLATE codes 0..=29.
const DIST_TABLE: [(u8, u8, u16); 30] = [
    (0, 0, 1), (1, 0, 2), (2, 0, 3), (3, 0, 4), (4, 1, 5),
    (5, 1, 7), (6, 2, 9), (7, 2, 13), (8, 3, 17), (9, 3, 25),
    (10, 4, 33), (11, 4, 49), (12, 5, 65), (13, 5, 97), (14, 6, 129),
    (15, 6, 193), (16, 7, 257), (17, 7, 385), (18, 8, 513), (19, 8, 769),
    (20, 9, 1025), (21, 9, 1537), (22, 10, 2049), (23, 10, 3073), (24, 11, 4097),
    (25, 11, 6145), (26, 12, 8193), (27, 12, 12289), (28, 13, 16385), (29, 13, 24577),
];

/// Fast RFC-1951 raw DEFLATE compression using LZ77 hash chain + Fixed Huffman block.
pub fn deflate_raw(input: &[u8]) -> Vec<u8> {
    let mut bw = BitWriter::new(input.len() / 2 + 16);
    // BFINAL=1, BTYPE=01 (fixed Huffman)
    bw.write_bits(1, 1);
    bw.write_bits(1, 2);

    const HASH_SIZE: usize = 1 << 14;
    const HASH_MASK: usize = HASH_SIZE - 1;
    let mut head = vec![u32::MAX; HASH_SIZE];
    let n = input.len();
    let mut pos = 0usize;

    let hash3 = |i: usize| -> usize {
        (((input[i] as usize) << 10) ^ ((input[i + 1] as usize) << 5) ^ (input[i + 2] as usize))
            & HASH_MASK
    };

    while pos < n {
        let mut best_len = 0usize;
        let mut best_dist = 0usize;

        if pos + 3 <= n {
            let h = hash3(pos);
            let prev = head[h];
            head[h] = pos as u32;
            if prev != u32::MAX {
                let p = prev as usize;
                let dist = pos - p;
                if dist > 0 && dist <= 32768 {
                    let max_l = (n - pos).min(258);
                    let mut l = 0;
                    while l < max_l && input[p + l] == input[pos + l] {
                        l += 1;
                    }
                    if l >= 3 {
                        best_len = l;
                        best_dist = dist;
                    }
                }
            }
        }

        if best_len >= 3 {
            // Emit length code
            let mut l_idx = 0;
            for (k, &(_, _, base)) in LEN_TABLE.iter().enumerate() {
                if best_len as u16 >= base {
                    l_idx = k;
                } else {
                    break;
                }
            }
            let (sym, eb, base) = LEN_TABLE[l_idx];
            write_fixed_lit(&mut bw, sym);
            if eb > 0 {
                bw.write_bits((best_len as u16 - base) as u32, eb);
            }

            // Emit distance code (5-bit fixed Huffman code MSB-first!)
            let mut d_idx = 0;
            for (k, &(_, _, base)) in DIST_TABLE.iter().enumerate() {
                if best_dist as u16 >= base {
                    d_idx = k;
                } else {
                    break;
                }
            }
            let (dsym, deb, dbase) = DIST_TABLE[d_idx];
            bw.write_huff(dsym as u32, 5);
            if deb > 0 {
                bw.write_bits((best_dist as u16 - dbase) as u32, deb);
            }

            // Update hash table for skipped bytes (capped for speed)
            let advance = best_len;
            for k in 1..advance.min(16) {
                if pos + k + 3 <= n {
                    let h = hash3(pos + k);
                    head[h] = (pos + k) as u32;
                }
            }
            pos += advance;
        } else {
            write_fixed_lit(&mut bw, input[pos] as u16);
            pos += 1;
        }
    }

    // End-of-block symbol 256
    write_fixed_lit(&mut bw, 256);
    bw.finish()
}

/// RFC-1950 zlib stream (2-byte header + raw DEFLATE + 4-byte big-endian Adler32).
pub fn zlib_compress(input: &[u8]) -> Vec<u8> {
    let raw = deflate_raw(input);
    let mut out = Vec::with_capacity(raw.len() + 6);
    out.push(0x78); // CMF: DEFLATE, 32K window
    out.push(0x01); // FLG: fastest, valid FCHECK ((0x78*256 + 0x01) % 31 == 0)
    out.extend_from_slice(&raw);
    out.extend_from_slice(&adler32(input).to_be_bytes());
    out
}

/// Build a valid standard ZIP archive (DEFLATE-compressed entries, compatible with 3MF / OPC readers).
pub fn build_zip(entries: &[(&str, &[u8])]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut central = Vec::new();

    for &(name, data) in entries {
        let offset = out.len() as u32;
        let crc = crc32(data);
        let compressed = deflate_raw(data);
        let (method, payload): (u16, &[u8]) = if compressed.len() < data.len() {
            (8, &compressed)
        } else {
            (0, data)
        };
        let name_bytes = name.as_bytes();

        // Local file header
        out.extend_from_slice(&0x0403_4b50_u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed
        out.extend_from_slice(&0u16.to_le_bytes()); // flags
        out.extend_from_slice(&method.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // mod time
        out.extend_from_slice(&0u16.to_le_bytes()); // mod date
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        out.extend_from_slice(&(data.len() as u32).to_le_bytes());
        out.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra len
        out.extend_from_slice(name_bytes);
        out.extend_from_slice(payload);

        // Central directory header
        central.extend_from_slice(&0x0201_4b50_u32.to_le_bytes());
        central.extend_from_slice(&20u16.to_le_bytes()); // version made by
        central.extend_from_slice(&20u16.to_le_bytes()); // version needed
        central.extend_from_slice(&0u16.to_le_bytes()); // flags
        central.extend_from_slice(&method.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes()); // mod time
        central.extend_from_slice(&0u16.to_le_bytes()); // mod date
        central.extend_from_slice(&crc.to_le_bytes());
        central.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        central.extend_from_slice(&(data.len() as u32).to_le_bytes());
        central.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes()); // extra
        central.extend_from_slice(&0u16.to_le_bytes()); // comment
        central.extend_from_slice(&0u16.to_le_bytes()); // disk start
        central.extend_from_slice(&0u16.to_le_bytes()); // int attrs
        central.extend_from_slice(&0u32.to_le_bytes()); // ext attrs
        central.extend_from_slice(&offset.to_le_bytes());
        central.extend_from_slice(name_bytes);
    }

    let cd_offset = out.len() as u32;
    let cd_size = central.len() as u32;
    out.extend_from_slice(&central);

    // End of Central Directory (EOCD)
    out.extend_from_slice(&0x0605_4b50_u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&(entries.len() as u16).to_le_bytes());
    out.extend_from_slice(&(entries.len() as u16).to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out
}
