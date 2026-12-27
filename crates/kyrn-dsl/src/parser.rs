use crate::lexer::{tokenize, Token, TokenKind};

#[derive(Debug, Clone)]
pub struct Program {
    pub stmts: Vec<Stmt>,
}

#[derive(Debug, Clone)]
pub enum Stmt {
    Let {
        name: String,
        value: Expr,
    },
    Assign {
        name: String,
        value: Expr,
    },
    FnDef {
        name: String,
        params: Vec<String>,
        body: Vec<Stmt>,
    },
    For {
        var: String,
        start: Expr,
        end: Expr,
        body: Vec<Stmt>,
    },
    Sketch {
        name: String,
        body: Vec<CallExpr>,
    },
    Part {
        name: String,
        body: Vec<Stmt>,
    },
    Assembly {
        name: String,
        body: Vec<Stmt>,
    },
    Expr(Expr),
}

#[derive(Debug, Clone)]
pub struct Arg {
    pub name: Option<String>,
    pub value: Expr,
}

#[derive(Debug, Clone)]
pub struct CallExpr {
    pub name: String,
    pub args: Vec<Arg>,
    pub block: Option<Vec<Stmt>>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
    Intersect,
    Pipe,
}

#[derive(Debug, Clone)]
pub enum Expr {
    Number(f64),
    Bool(bool),
    Str(String),
    Ident(String),
    Tuple(Vec<Expr>),
    List(Vec<Expr>),
    UnaryNeg(Box<Expr>),
    Binary {
        op: BinOp,
        lhs: Box<Expr>,
        rhs: Box<Expr>,
    },
    Call(CallExpr),
}

const MAX_PARSE_DEPTH: usize = 32;

struct Parser {
    tokens: Vec<Token>,
    pos: usize,
    depth: usize,
}

impl Parser {
    fn new(tokens: Vec<Token>) -> Self {
        Self {
            tokens,
            pos: 0,
            depth: 0,
        }
    }

    fn enter(&mut self) -> Result<(), String> {
        if self.depth >= MAX_PARSE_DEPTH {
            return Err(format!(
                "Line {}: maximum nesting depth ({MAX_PARSE_DEPTH}) exceeded",
                self.peek().line
            ));
        }
        self.depth += 1;
        Ok(())
    }

    fn leave(&mut self) {
        self.depth = self.depth.saturating_sub(1);
    }

    fn peek(&self) -> &Token {
        &self.tokens[self.pos.min(self.tokens.len() - 1)]
    }

    fn peek_next(&self) -> &Token {
        &self.tokens[(self.pos + 1).min(self.tokens.len() - 1)]
    }

    fn bump(&mut self) -> Token {
        let t = self.peek().clone();
        if self.pos + 1 < self.tokens.len() {
            self.pos += 1;
        }
        t
    }

    fn expect(&mut self, expected: TokenKind) -> Result<(), String> {
        let t = self.bump();
        if t.kind == expected {
            Ok(())
        } else {
            Err(format!(
                "Line {}: expected {:?}, got {:?}",
                t.line, expected, t.kind
            ))
        }
    }

    fn parse_program(&mut self) -> Result<Program, String> {
        let mut stmts = Vec::new();
        while self.peek().kind != TokenKind::Eof {
            while self.peek().kind == TokenKind::Semi {
                self.bump();
            }
            if self.peek().kind == TokenKind::Eof {
                break;
            }
            stmts.push(self.parse_stmt()?);
        }
        Ok(Program { stmts })
    }

    fn parse_stmt(&mut self) -> Result<Stmt, String> {
        self.enter()?;
        let res = self.parse_stmt_inner();
        self.leave();
        res
    }

    fn parse_stmt_inner(&mut self) -> Result<Stmt, String> {
        match &self.peek().kind {
            TokenKind::Ident(s) if s == "let" => {
                self.bump();
                let name = match self.bump().kind {
                    TokenKind::Ident(n) => n,
                    other => return Err(format!("Expected variable name after `let`, got {:?}", other)),
                };
                self.expect(TokenKind::Eq)?;
                let value = self.parse_expr()?;
                if self.peek().kind == TokenKind::Semi {
                    self.bump();
                }
                Ok(Stmt::Let { name, value })
            }
            TokenKind::Ident(s) if s == "sketch" => {
                self.bump();
                let name = match self.bump().kind {
                    TokenKind::Ident(n) => n,
                    other => return Err(format!("Expected sketch name, got {:?}", other)),
                };
                self.expect(TokenKind::LBrace)?;
                let mut calls = Vec::new();
                while self.peek().kind != TokenKind::RBrace && self.peek().kind != TokenKind::Eof {
                    while self.peek().kind == TokenKind::Semi {
                        self.bump();
                    }
                    if self.peek().kind == TokenKind::RBrace {
                        break;
                    }
                    let expr = self.parse_expr()?;
                    match expr {
                        Expr::Call(c) => calls.push(c),
                        _ => return Err("Sketch body entries must be entity/constraint calls".to_string()),
                    }
                    if self.peek().kind == TokenKind::Semi {
                        self.bump();
                    }
                }
                self.expect(TokenKind::RBrace)?;
                Ok(Stmt::Sketch { name, body: calls })
            }
            TokenKind::Ident(s) if s == "fn" => {
                self.bump();
                let name = match self.bump().kind {
                    TokenKind::Ident(n) => n,
                    other => return Err(format!("Expected function name after `fn`, got {:?}", other)),
                };
                self.expect(TokenKind::LParen)?;
                let mut params = Vec::new();
                while self.peek().kind != TokenKind::RParen && self.peek().kind != TokenKind::Eof {
                    match self.bump().kind {
                        TokenKind::Ident(p) => params.push(p),
                        other => return Err(format!("Expected parameter name, got {:?}", other)),
                    }
                    if self.peek().kind == TokenKind::Comma {
                        self.bump();
                    } else {
                        break;
                    }
                }
                self.expect(TokenKind::RParen)?;
                self.expect(TokenKind::LBrace)?;
                let body = self.parse_block_stmts()?;
                self.expect(TokenKind::RBrace)?;
                Ok(Stmt::FnDef { name, params, body })
            }
            TokenKind::Ident(s) if s == "for" => {
                self.bump();
                let var = match self.bump().kind {
                    TokenKind::Ident(n) => n,
                    other => return Err(format!("Expected loop variable after `for`, got {:?}", other)),
                };
                match self.bump().kind {
                    TokenKind::Ident(ref k) if k == "in" => {}
                    other => return Err(format!("Expected `in` in `for` loop, got {:?}", other)),
                }
                let start = self.parse_expr()?;
                self.expect(TokenKind::DotDot)?;
                let end = self.parse_expr()?;
                self.expect(TokenKind::LBrace)?;
                let body = self.parse_block_stmts()?;
                self.expect(TokenKind::RBrace)?;
                Ok(Stmt::For {
                    var,
                    start,
                    end,
                    body,
                })
            }
            TokenKind::Ident(s) if s == "part" => {
                self.bump();
                let name = match self.bump().kind {
                    TokenKind::Ident(n) => n,
                    other => return Err(format!("Expected part name, got {:?}", other)),
                };
                self.expect(TokenKind::LBrace)?;
                let body = self.parse_block_stmts()?;
                self.expect(TokenKind::RBrace)?;
                Ok(Stmt::Part { name, body })
            }
            TokenKind::Ident(s) if s == "assembly" => {
                self.bump();
                let name = match self.bump().kind {
                    TokenKind::Ident(n) => n,
                    other => return Err(format!("Expected assembly name, got {:?}", other)),
                };
                self.expect(TokenKind::LBrace)?;
                let body = self.parse_block_stmts()?;
                self.expect(TokenKind::RBrace)?;
                Ok(Stmt::Assembly { name, body })
            }
            TokenKind::Ident(_) if self.peek_next().kind == TokenKind::Eq => {
                let name = match self.bump().kind {
                    TokenKind::Ident(n) => n,
                    _ => unreachable!(),
                };
                self.bump(); // '='
                let value = self.parse_expr()?;
                if self.peek().kind == TokenKind::Semi {
                    self.bump();
                }
                Ok(Stmt::Assign { name, value })
            }
            _ => {
                let e = self.parse_expr()?;
                if self.peek().kind == TokenKind::Semi {
                    self.bump();
                }
                Ok(Stmt::Expr(e))
            }
        }
    }

    fn parse_block_stmts(&mut self) -> Result<Vec<Stmt>, String> {
        let mut stmts = Vec::new();
        while self.peek().kind != TokenKind::RBrace && self.peek().kind != TokenKind::Eof {
            while self.peek().kind == TokenKind::Semi {
                self.bump();
            }
            if self.peek().kind == TokenKind::RBrace {
                break;
            }
            stmts.push(self.parse_stmt()?);
        }
        Ok(stmts)
    }

    fn parse_expr(&mut self) -> Result<Expr, String> {
        self.enter()?;
        let res = self.parse_pipe();
        self.leave();
        res
    }

    fn parse_pipe(&mut self) -> Result<Expr, String> {
        let mut lhs = self.parse_add_sub()?;
        while self.peek().kind == TokenKind::Pipe {
            self.bump();
            let rhs = self.parse_add_sub()?;
            lhs = Expr::Binary {
                op: BinOp::Pipe,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_add_sub(&mut self) -> Result<Expr, String> {
        let mut lhs = self.parse_mul_div()?;
        loop {
            let op = match self.peek().kind {
                TokenKind::Plus => BinOp::Add,
                TokenKind::Minus => BinOp::Sub,
                TokenKind::Amp => BinOp::Intersect,
                _ => break,
            };
            self.bump();
            let rhs = self.parse_mul_div()?;
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_mul_div(&mut self) -> Result<Expr, String> {
        let mut lhs = self.parse_unary()?;
        loop {
            let op = match self.peek().kind {
                TokenKind::Star => BinOp::Mul,
                TokenKind::Slash => BinOp::Div,
                _ => break,
            };
            self.bump();
            let rhs = self.parse_unary()?;
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_unary(&mut self) -> Result<Expr, String> {
        if self.peek().kind == TokenKind::Minus {
            self.bump();
            self.enter()?;
            let e = self.parse_unary();
            self.leave();
            return Ok(Expr::UnaryNeg(Box::new(e?)));
        }
        self.parse_postfix()
    }

    /// Parse postfix dot-method calls (`solid.mirror(plane="YZ")`, `solid.linear_pattern(...)`,
    /// `solid.circular_pattern(...)`) by desugaring cleanly into `BinOp::Pipe` so both
    /// `a.op(...)` and `a | op(...)` share identical evaluation & incremental `EvalCache` paths!
    fn parse_postfix(&mut self) -> Result<Expr, String> {
        let mut lhs = self.parse_primary()?;
        while self.peek().kind == TokenKind::Dot {
            self.bump(); // '.'
            let method = match self.bump().kind {
                TokenKind::Ident(name) => name,
                other => {
                    return Err(format!(
                        "Expected method name after '.', got {:?}",
                        other
                    ))
                }
            };
            self.expect(TokenKind::LParen)?;
            let mut args = Vec::new();
            while self.peek().kind != TokenKind::RParen && self.peek().kind != TokenKind::Eof {
                let arg_name = if let TokenKind::Ident(k) = &self.peek().kind {
                    if self.peek_next().kind == TokenKind::Eq {
                        let key = k.clone();
                        self.bump();
                        self.bump();
                        Some(key)
                    } else {
                        None
                    }
                } else {
                    None
                };
                let val = self.parse_expr()?;
                args.push(Arg {
                    name: arg_name,
                    value: val,
                });
                if self.peek().kind == TokenKind::Comma {
                    self.bump();
                } else {
                    break;
                }
            }
            self.expect(TokenKind::RParen)?;
            let block = if self.peek().kind == TokenKind::LBrace {
                self.bump();
                let stmts = self.parse_block_stmts()?;
                self.expect(TokenKind::RBrace)?;
                Some(stmts)
            } else {
                None
            };
            lhs = Expr::Binary {
                op: BinOp::Pipe,
                lhs: Box::new(lhs),
                rhs: Box::new(Expr::Call(CallExpr {
                    name: method,
                    args,
                    block,
                })),
            };
        }
        Ok(lhs)
    }

    fn parse_primary(&mut self) -> Result<Expr, String> {
        let t = self.bump();
        match t.kind {
            TokenKind::Number(v) => Ok(Expr::Number(v)),
            TokenKind::Str(s) => Ok(Expr::Str(s)),
            TokenKind::Ident(s) => {
                if s == "true" {
                    return Ok(Expr::Bool(true));
                }
                if s == "false" {
                    return Ok(Expr::Bool(false));
                }
                if self.peek().kind == TokenKind::LParen {
                    self.bump(); // '('
                    let mut args = Vec::new();
                    while self.peek().kind != TokenKind::RParen
                        && self.peek().kind != TokenKind::Eof
                    {
                        // Check named argument `ident = expr`
                        let arg_name = if let TokenKind::Ident(k) = &self.peek().kind {
                            if self.peek_next().kind == TokenKind::Eq {
                                let key = k.clone();
                                self.bump();
                                self.bump();
                                Some(key)
                            } else {
                                None
                            }
                        } else {
                            None
                        };
                        let val = self.parse_expr()?;
                        args.push(Arg {
                            name: arg_name,
                            value: val,
                        });
                        if self.peek().kind == TokenKind::Comma {
                            self.bump();
                        } else {
                            break;
                        }
                    }
                    self.expect(TokenKind::RParen)?;
                    let block = if self.peek().kind == TokenKind::LBrace {
                        self.bump();
                        let stmts = self.parse_block_stmts()?;
                        self.expect(TokenKind::RBrace)?;
                        Some(stmts)
                    } else {
                        None
                    };
                    Ok(Expr::Call(CallExpr {
                        name: s,
                        args,
                        block,
                    }))
                } else {
                    Ok(Expr::Ident(s))
                }
            }
            TokenKind::LParen => {
                let first = self.parse_expr()?;
                if self.peek().kind == TokenKind::Comma {
                    let mut items = vec![first];
                    while self.peek().kind == TokenKind::Comma {
                        self.bump();
                        if self.peek().kind == TokenKind::RParen {
                            break;
                        }
                        items.push(self.parse_expr()?);
                    }
                    self.expect(TokenKind::RParen)?;
                    Ok(Expr::Tuple(items))
                } else {
                    self.expect(TokenKind::RParen)?;
                    Ok(first)
                }
            }
            TokenKind::LBracket => {
                let mut items = Vec::new();
                while self.peek().kind != TokenKind::RBracket && self.peek().kind != TokenKind::Eof {
                    items.push(self.parse_expr()?);
                    if self.peek().kind == TokenKind::Comma {
                        self.bump();
                    } else {
                        break;
                    }
                }
                self.expect(TokenKind::RBracket)?;
                Ok(Expr::List(items))
            }
            other => Err(format!(
                "Line {}: unexpected token {:?} in expression",
                t.line, other
            )),
        }
    }
}

pub fn parse_program(src: &str) -> Result<Program, String> {
    let tokens = tokenize(src)?;
    let mut p = Parser::new(tokens);
    p.parse_program()
}
