//! The DISPLAY BUILD of the viewer: a hidden child process builds the design and writes one
//! generation's files, another answers exact queries about them. The kernel runs only in
//! these children, so a crash or a hang in it never takes the viewer server down.

pub mod protocol;
