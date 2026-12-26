//! An operation that the limit of work has stopped leaves nothing behind: the operations after it give the same bytes as
//! in a process that never stopped one.

#![cfg(feature = "kernel")]

use datum_kernel::{new_ctx, set_work_limit, Digests, OcctCtx, Result, UniquePtr};

fn ctx() -> UniquePtr<OcctCtx> {
    new_ctx(Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    })
}

/// The shapes that the operations take. They are made without a limit that matters.
fn operands(c: &mut UniquePtr<OcctCtx>) -> Vec<usize> {
    let plate = c.pin_mut().box3(30.0, 30.0, 10.0).unwrap();
    let pin = c.pin_mut().cylinder(12.0, 25.0).unwrap();
    let pin = c.pin_mut().translate(pin, 30.0, 15.0, -5.0).unwrap();
    let ball = c.pin_mut().sphere(14.0).unwrap();
    let ball = c.pin_mut().translate(ball, 4.0, 4.0, 10.0).unwrap();
    vec![plate, pin, ball]
}

/// An operation and all that is told about its result.
fn run(c: &mut UniquePtr<OcctCtx>, on: &[usize], op: usize) -> Result<Vec<u8>> {
    let done = match op {
        0 => c.pin_mut().fuse(on[0], on[1])?,
        1 => c.pin_mut().cut(on[0], on[2])?,
        2 => c.pin_mut().fillet(on[0], 2.0)?,
        3 => c.pin_mut().chamfer(on[0], 2.0)?,
        _ => c
            .pin_mut()
            .shell(on[0], &[15.0, 15.0, 10.0, 0.0, 0.0, 1.0], 1.0)?,
    };
    let (mut at, mut of) = (Vec::new(), Vec::new());
    c.pin_mut().triangulate(done, 0.02, &mut at, &mut of)?;
    let volume = c.volume(done)?;
    let mut bytes = c.brep_bytes(done)?;
    bytes.extend(at.iter().flat_map(|v| v.to_le_bytes()));
    bytes.extend(of.iter().flat_map(|v| v.to_le_bytes()));
    bytes.extend(volume.to_le_bytes());
    Ok(bytes)
}

const OPERATIONS: usize = 5;

/// In a process of its own: nothing was stopped before. (One test in this file, so the limit is nobody else's.)
#[test]
fn a_stopped_operation_leaves_nothing_behind() {
    for threads in [1, 3] {
        occt_parallel::set_threads(threads);
        // The stops come first: whatever a cache has from before would hide what a stop leaves in it.
        let mut c = ctx();
        let on = operands(&mut c);
        let mut after = Vec::new();
        for op in 0..OPERATIONS {
            let mut steps = 100;
            let mut stopped = 0;
            loop {
                set_work_limit(steps, 0);
                let done = run(&mut c, &on, op);
                set_work_limit(u64::MAX, 0);
                match done {
                    Ok(_) => break,
                    Err(e) => assert!(e.what().contains("E0519"), "{}", e.what()),
                }
                stopped += 1;
                // The next operation, another one than the one that was stopped, and then that one.
                after.push((
                    (op + 1) % OPERATIONS,
                    run(&mut c, &on, (op + 1) % OPERATIONS).unwrap(),
                ));
                after.push((op, run(&mut c, &on, op).unwrap()));
                steps += steps / 2;
            }
            assert!(
                stopped > 5,
                "operation {op} was stopped {stopped} times only"
            );
        }
        let fresh: Vec<Vec<u8>> = (0..OPERATIONS)
            .map(|op| {
                let mut c = ctx();
                let on = operands(&mut c);
                run(&mut c, &on, op).unwrap()
            })
            .collect();
        for (i, (op, bytes)) in after.iter().enumerate() {
            assert!(
                *bytes == fresh[*op],
                "run {i}, operation {op}, {threads} threads"
            );
        }
    }
}
