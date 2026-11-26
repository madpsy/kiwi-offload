//! The callsign a decode was sent by, exactly as ubersdr-skimmer takes it (ported from its src/ft8_message.cpp:
//! extract_sender, valid_call, normalize_call, and src/wspr.cpp: call_of), so counts of callsigns heard compare with
//! the skimmer's.

use regex::Regex;
use std::sync::OnceLock;

/// As parser.go: an optional prefix (a visitor's), a call, an optional suffix. After the digit up to seven characters:
/// special event calls (HB9SPACE, GB2025ROSE) run longer than everyday ones.
fn call_pattern() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new("^([A-Z0-9]{1,4}/)?[A-Z0-9]{1,3}[0-9][A-Z0-9]{0,6}[A-Z](/[A-Z0-9]{1,4})?$").unwrap())
}

/// Words after CQ that are not the caller (CQ DX ..., CQ TEST ...).
fn contest_word(w: &str) -> bool {
    ["DX", "NA", "SA", "EU", "AF", "AS", "OC", "FD", "WW", "TEST"].contains(&w)
}

/// (std::toupper on each byte: ASCII only)
fn upper(s: &str) -> String {
    s.to_ascii_uppercase()
}

/// Go's strings.Fields: split on runs of white space.
fn fields(s: &str) -> Vec<&str> {
    s.split_ascii_whitespace().collect()
}

/// Go's strings.Trim(call, "<>"): every < and > off both ends.
pub fn normalize_call(call: &str) -> String {
    call.trim_matches(|c| c == '<' || c == '>').to_string()
}

pub fn valid_call(s: &str) -> bool {
    let c = upper(&normalize_call(s));
    if c.len() < 3 || c.len() > 15 {
        return false;
    }
    call_pattern().is_match(&c)
}

/// The FT8 / FT4 message's sender (ft8::extract_sender's call): None when there is none.
pub fn ft_sender(message: &str) -> Option<String> {
    let f = fields(message);
    if f.len() < 2 {
        return None;
    }
    let mut call_at = 1;
    if f[0] == "CQ" || f[0] == "CQ_" {
        // CQ DX X ..., or CQ followed by anything not a call (CQ VK LA2JKA): the caller is the word after it.
        if f.len() >= 3 && (contest_word(&upper(f[1])) || !valid_call(f[1])) {
            call_at = 2;
        }
    } else if f.len() >= 4 && f[1] == "RR73;" {
        // A DXpedition's fox ending one QSO and starting the next, "K1ABC RR73; W9XYZ <KH1/KH7Z> -08": the fox is the
        // fourth word, no locator.
        call_at = 3;
    }
    // Anything else, "<...> X" included: the second word sends.
    (f.len() > call_at && valid_call(f[call_at])).then(|| normalize_call(f[call_at]))
}

/// The WSPR message's call (wspr.cpp's call_of on its first word): none from an unresolved hash; a resolved one's
/// brackets taken off.
pub fn wspr_call(message: &str) -> Option<String> {
    let w = fields(message).first().copied()?;
    if w.contains("<...>") {
        return None;
    }
    let mut c = w;
    if c.len() > 2 && c.starts_with('<') && c.ends_with('>') {
        c = &c[1..c.len() - 1];
    }
    (!c.is_empty()).then(|| c.to_string())
}

/// The call a decode of `mode` was sent by.
pub fn sender(message: &str, mode: crate::decode::DMode) -> Option<String> {
    match mode {
        crate::decode::DMode::Wspr => wspr_call(message),
        _ => ft_sender(message),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ft_senders_as_the_skimmer_takes_them() {
        assert_eq!(ft_sender("CQ HA5CTI JN86").as_deref(), Some("HA5CTI"));
        assert_eq!(ft_sender("CQ DX K1ABC FN42").as_deref(), Some("K1ABC"));
        assert_eq!(ft_sender("CQ TEST K1ABC FN42").as_deref(), Some("K1ABC"));
        assert_eq!(ft_sender("CQ VK LA2JKA JO59").as_deref(), Some("LA2JKA"));
        assert_eq!(ft_sender("CQ POTA EA3EAT JN01").as_deref(), Some("EA3EAT"));
        assert_eq!(ft_sender("UA4AGU CN8NS IM63").as_deref(), Some("CN8NS"));
        assert_eq!(ft_sender("EP2AES SP9ALK KO00").as_deref(), Some("SP9ALK"));
        assert_eq!(ft_sender("SV1EKI IW2CNR RR73").as_deref(), Some("IW2CNR"));
        assert_eq!(ft_sender("K1ABC RR73; W9XYZ <KH1/KH7Z> -08").as_deref(), Some("KH1/KH7Z"));
        assert_eq!(ft_sender("<...> DA0M JO50").as_deref(), Some("DA0M"));
        assert_eq!(ft_sender("SP3SWL <YO1BRANCUSI> +07"), None); // (too long after the digit)
        assert_eq!(ft_sender("<EO35UARL> LY2KM -07").as_deref(), Some("LY2KM"));
        assert_eq!(ft_sender("DL2LUS <...> 73"), None);
        assert_eq!(ft_sender("CQ OL900LTV").as_deref(), Some("OL900LTV"));
        assert_eq!(ft_sender("CQ A61FJ/55").as_deref(), Some("A61FJ/55"));
        assert_eq!(ft_sender("HB9SPACE").as_deref(), None);
        assert!(valid_call("GB2025ROSE") && valid_call("PJ4/K1ABC") && valid_call("K1ABC/P") && !valid_call("RR73") && !valid_call("JN86"));
    }

    #[test]
    fn wspr_calls_as_the_skimmer_takes_them() {
        assert_eq!(wspr_call("K1ABC FN42 37").as_deref(), Some("K1ABC"));
        assert_eq!(wspr_call("PJ4/K1ABC 37").as_deref(), Some("PJ4/K1ABC"));
        assert_eq!(wspr_call("<PJ4/K1ABC> FK52UD 37").as_deref(), Some("PJ4/K1ABC"));
        assert_eq!(wspr_call("<...> FK52UD 37"), None);
    }
}
