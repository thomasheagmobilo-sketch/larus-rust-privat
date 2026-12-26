//! Host: Rahmen der festen Probe (Referenz fuer den Renode-Test cantest)
include!("../../../can_frames.rs");
fn main() {
    can_output(&fixture(), true, GIT_TAG_DEC, |id, dlc, d| {
        print!("{:03x} {} ", id, dlc);
        for k in 0..dlc as usize { print!("{:02x}", d[k]); }
        println!();
    });
}
