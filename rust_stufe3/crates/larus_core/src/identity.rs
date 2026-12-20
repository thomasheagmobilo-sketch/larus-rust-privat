//! AP-Kennung (SSID, Passwort), Portierung von `ap_identity.cpp` (ohne NVS/RNG-Zugriff).
pub const NVS_NAMESPACE: &str = "apident";
pub const NVS_KEY_PASSWORD: &str = "password";
const ALPHABET: &[u8; 32] = b"0123456789ABCDEFGHJKMNPQRSTVWXYZ";

/// Crockford-Base32, abgeschnitten auf `cap-1` Zeichen (wie `base32EncodeCrockford`).
pub fn base32_crockford(data: &[u8], cap: usize) -> String {
    let mut out = String::new();
    let mut buf: u32 = 0;
    let mut bits: i32 = 0;
    for &b in data {
        buf = (buf << 8) | b as u32;
        bits += 8;
        while bits >= 5 {
            bits -= 5;
            let idx = ((buf >> bits) & 0x1F) as usize;
            if out.len() + 1 < cap { out.push(ALPHABET[idx] as char); }
        }
    }
    if bits > 0 {
        let idx = ((buf << (5 - bits)) & 0x1F) as usize;
        if out.len() + 1 < cap { out.push(ALPHABET[idx] as char); }
    }
    out
}

/// `Larus_%04X` aus den MAC-Bytes 4 und 5 (efuse-MAC: Byte 0 = niedrigstes Byte, daher dieselbe
/// Auswahl wie im C++-Original: `(((mac>>32)&0xFF)<<8) | ((mac>>40)&0xFF)`).
pub fn ssid_from_efuse_mac(mac: u64) -> String {
    let uid = ((((mac >> 32) & 0xFF) << 8) | ((mac >> 40) & 0xFF)) as u16;
    format!("Larus_{:04X}", uid)
}

/// 10 Zufallsbytes -> 16 Zeichen.
pub fn password_from_random(bytes: &[u8; 10]) -> String { base32_crockford(bytes, 33) }

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn vektoren() {
        // Von Hand mit Python (Crockford-Alphabet) gerechnet.
        assert_eq!(base32_crockford(&[0; 10], 33), "0000000000000000");
        assert_eq!(base32_crockford(&[0xFF; 10], 33), "ZZZZZZZZZZZZZZZZ");
        assert_eq!(base32_crockford(b"Hello", 33), "91JPRV3F");
        assert_eq!(base32_crockford(b"Hello", 5), "91JP");
        assert_eq!(ssid_from_efuse_mac(0x0000_BEEF_CAFE_1234), "Larus_EFBE");
    }
}
