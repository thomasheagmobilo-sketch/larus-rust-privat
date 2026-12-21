//! Host: ini_parse.rs auf Dateien anwenden (Ausgabe wie ref/ini_ref)
include!("../../../ini_parse.rs");
fn main() {
    let mut out = String::new();
    for path in std::env::args().skip(1) {
        let data = std::fs::read(&path).unwrap();
        let mut i = 0usize;
        let ee = std::cell::RefCell::new(std::collections::HashMap::<u32, f32>::new());
        let log = std::cell::RefCell::new(String::new());
        let r = read_init_file(
            || { if i < data.len() { i += 1; Some(data[i - 1]) } else { None } },
            &mut |id| ee.borrow().get(&id).copied(),
            &mut |id, v| { ee.borrow_mut().insert(id, v); log.borrow_mut().push_str(&format!("W {} {:08x}\n", id, v.to_bits())); true });
        out += &format!("# {}\n{}RET {}\n", path, log.borrow(), if r { 1 } else { 0 });
    }
    print!("{}", out);
}
