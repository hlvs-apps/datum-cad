//! What of the bodies in STEP files could not be read: a line for each file in which there is something.
//! `cargo run --release -p occt-step --example unread FILE...`

use occt_step::for_datum::StepTree;

fn main() {
    let (mut nb, mut found) = (0, 0);
    for path in std::env::args().skip(1) {
        nb += 1;
        let Ok(bytes) = std::fs::read(&path) else { continue };
        let started = std::time::Instant::now();
        match StepTree::new(&path, bytes, None) {
            Ok(tree) => {
                for u in tree.unread.iter().take(3) {
                    println!("{path}: {} {:?}", u.what, u.products);
                }
                found += usize::from(!tree.unread.is_empty());
            }
            Err(e) => println!("{path}: ERROR {e}"),
        }
        if started.elapsed().as_secs() > 5 {
            println!("{path}: {:.1} s", started.elapsed().as_secs_f64());
        }
    }
    println!("{found} of {nb} files");
}
