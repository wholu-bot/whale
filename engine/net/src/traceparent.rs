//! W3C traceparent format/parse, ported from `Traceparent.h`.
//! Exactly 55 chars: `00-<32 lowercase hex>-<16 lowercase hex>-<2 hex flags>`.
//! Uppercase is rejected (not normalized); only the sampled bit is kept.

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TraceSpanContext {
    pub trace_id: [u8; 16],
    pub span_id: [u8; 8],
    pub sampled: bool,
}
impl TraceSpanContext {
    pub fn valid(&self) -> bool {
        self.trace_id.iter().any(|&b| b != 0) || self.span_id.iter().any(|&b| b != 0)
    }
    pub fn new(trace_id: [u8; 16], span_id: [u8; 8], sampled: bool) -> Self {
        Self {
            trace_id,
            span_id,
            sampled,
        }
    }
}

pub fn format_traceparent(ctx: &TraceSpanContext) -> String {
    if !ctx.valid() {
        return String::new();
    }
    let mut out = String::with_capacity(55);
    out.push_str("00-");
    for b in ctx.trace_id {
        out.push_str(&format!("{b:02x}"));
    }
    out.push('-');
    for b in ctx.span_id {
        out.push_str(&format!("{b:02x}"));
    }
    out.push_str(if ctx.sampled { "-01" } else { "-00" });
    out
}

fn hex_value(c: u8) -> Option<u32> {
    match c {
        b'0'..=b'9' => Some((c - b'0') as u32),
        b'a'..=b'f' => Some((c - b'a' + 10) as u32),
        _ => None,
    }
}
fn parse_field(field: &[u8], out: &mut [u8]) -> bool {
    if field.len() != out.len() * 2 {
        return false;
    }
    for i in 0..out.len() {
        let Some(hi) = hex_value(field[i * 2]) else {
            return false;
        };
        let Some(lo) = hex_value(field[i * 2 + 1]) else {
            return false;
        };
        out[i] = ((hi << 4) | lo) as u8;
    }
    true
}

pub fn parse_traceparent(value: &str) -> Option<TraceSpanContext> {
    let b = value.as_bytes();
    if b.len() != 55 || &b[0..2] != b"00" || b[2] != b'-' || b[35] != b'-' || b[52] != b'-' {
        return None;
    }
    let mut ctx = TraceSpanContext::default();
    if !parse_field(&b[3..35], &mut ctx.trace_id) || !parse_field(&b[36..52], &mut ctx.span_id) {
        return None;
    }
    let flags_hi = hex_value(b[53])?;
    let flags_lo = hex_value(b[54])?;
    let flags = ((flags_hi << 4) | flags_lo) as u8;
    ctx.sampled = flags & 0x01 != 0;
    if !ctx.valid() {
        return None;
    }
    Some(ctx)
}
