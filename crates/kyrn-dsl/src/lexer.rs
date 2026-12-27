#[derive(Debug, Clone, PartialEq)]
pub enum TokenKind {
    Ident(String),
    Number(f64), // Already scaled by unit suffix if present (mm=1, cm=10, in=25.4, deg=PI/180, rad=1)
    Str(String),
    LParen,
    RParen,
    LBrace,
    RBrace,
    LBracket,
    RBracket,
    Comma,
    Colon,
    Semi,
    Pipe,
    Plus,
    Minus,
    Star,
    Slash,
    Amp,
    Eq,
    Dot,
    DotDot,
    Eof,
}

#[derive(Debug, Clone)]
pub struct Token {
    pub kind: TokenKind,
    pub line: usize,
}

pub fn tokenize(src: &str) -> Result<Vec<Token>, String> {
    let bytes = src.as_bytes();
    let n = bytes.len();
    let mut i = 0usize;
    let mut line = 1usize;
    let mut out = Vec::new();

    while i < n {
        let c = bytes[i];
        if c == b'\n' {
            line += 1;
            i += 1;
            continue;
        }
        if c.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        // Comments: `// ...` or `# ...` or `/* ... */`
        if c == b'#' || (c == b'/' && i + 1 < n && bytes[i + 1] == b'/') {
            while i < n && bytes[i] != b'\n' {
                i += 1;
            }
            continue;
        }
        if c == b'/' && i + 1 < n && bytes[i + 1] == b'*' {
            i += 2;
            while i + 1 < n && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                if bytes[i] == b'\n' {
                    line += 1;
                }
                i += 1;
            }
            i = (i + 2).min(n);
            continue;
        }

        // String literal
        if c == b'"' {
            i += 1;
            let start = i;
            while i < n && bytes[i] != b'"' {
                if bytes[i] == b'\n' {
                    line += 1;
                }
                i += 1;
            }
            if i >= n {
                return Err(format!("Line {line}: unterminated string literal"));
            }
            let s = String::from_utf8_lossy(&bytes[start..i]).to_string();
            i += 1;
            out.push(Token {
                kind: TokenKind::Str(s),
                line,
            });
            continue;
        }

        // Number + optional unit suffix (`mm`, `cm`, `in`, `deg`, `rad`)
        if c.is_ascii_digit() || (c == b'.' && i + 1 < n && bytes[i + 1].is_ascii_digit()) {
            let start = i;
            while i < n && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
                if bytes[i] == b'.' && i + 1 < n && bytes[i + 1] == b'.' {
                    break;
                }
                i += 1;
            }
            if i < n && (bytes[i] == b'e' || bytes[i] == b'E') {
                i += 1;
                if i < n && (bytes[i] == b'+' || bytes[i] == b'-') {
                    i += 1;
                }
                while i < n && bytes[i].is_ascii_digit() {
                    i += 1;
                }
            }
            let num_str = std::str::from_utf8(&bytes[start..i])
                .map_err(|e| format!("Line {line}: invalid utf8: {e}"))?;
            let mut val: f64 = num_str
                .parse()
                .map_err(|e| format!("Line {line}: invalid number '{num_str}': {e}"))?;

            // Check unit suffix immediately following number
            let u_start = i;
            while i < n && bytes[i].is_ascii_alphabetic() {
                i += 1;
            }
            if i > u_start {
                let unit = std::str::from_utf8(&bytes[u_start..i]).unwrap_or("");
                match unit {
                    "mm" | "rad" => {}
                    "cm" => val *= 10.0,
                    "m" => val *= 1000.0,
                    "in" => val *= 25.4,
                    "deg" => val = val.to_radians(),
                    _ => return Err(format!("Line {line}: unknown unit suffix '{unit}'")),
                }
            }
            if !val.is_finite() {
                return Err(format!("Line {line}: number literal '{num_str}' is out of finite range"));
            }
            out.push(Token {
                kind: TokenKind::Number(val),
                line,
            });
            continue;
        }

        // Identifier / keyword
        if c.is_ascii_alphabetic() || c == b'_' {
            let start = i;
            while i < n && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
                i += 1;
            }
            let ident = std::str::from_utf8(&bytes[start..i]).unwrap().to_string();
            out.push(Token {
                kind: TokenKind::Ident(ident),
                line,
            });
            continue;
        }

        // Punctuation & operators
        if c == b'.' && i + 1 < n && bytes[i + 1] == b'.' {
            out.push(Token {
                kind: TokenKind::DotDot,
                line,
            });
            i += 2;
            continue;
        }

        let kind = match c {
            b'(' => TokenKind::LParen,
            b')' => TokenKind::RParen,
            b'{' => TokenKind::LBrace,
            b'}' => TokenKind::RBrace,
            b'[' => TokenKind::LBracket,
            b']' => TokenKind::RBracket,
            b',' => TokenKind::Comma,
            b':' => TokenKind::Colon,
            b';' => TokenKind::Semi,
            b'|' => TokenKind::Pipe,
            b'+' => TokenKind::Plus,
            b'-' => TokenKind::Minus,
            b'*' => TokenKind::Star,
            b'/' => TokenKind::Slash,
            b'&' => TokenKind::Amp,
            b'=' => TokenKind::Eq,
            b'.' => TokenKind::Dot,
            _ => {
                return Err(format!(
                    "Line {line}: unexpected character '{}'",
                    c as char
                ))
            }
        };
        out.push(Token { kind, line });
        i += 1;
    }

    out.push(Token {
        kind: TokenKind::Eof,
        line,
    });
    Ok(out)
}
