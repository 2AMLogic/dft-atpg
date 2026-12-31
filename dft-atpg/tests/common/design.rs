//! The `DesignBuilder` helpers that the integration tests share: declare a
//! primary input or a gate by net name, and build or stitch a design that
//! the test knows to be valid.
//!
//! A test declares it with `#[path = "common/design.rs"]`, or takes the
//! same functions from `common/shift.rs`.

// Every test binary compiles this module for itself and uses only part of
// it.
#![allow(dead_code)]

use dft_atpg::fault::{GateKind, NetId};
use dft_atpg::scan::{Design, DesignBuilder, Stitched};

pub fn input(builder: &mut DesignBuilder, name: &str) -> NetId {
    let net = builder.net(name);
    builder.add_primary_input(net);
    net
}

pub fn gate(builder: &mut DesignBuilder, name: &str, kind: GateKind, inputs: &[NetId]) -> NetId {
    let net = builder.net(name);
    builder.add_gate(kind, net, inputs);
    net
}

pub fn build(builder: DesignBuilder) -> Design {
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid design was rejected: {error}"))
}

pub fn stitch(design: &Design, chains: usize) -> Stitched {
    design
        .stitch(chains)
        .unwrap_or_else(|diagnostics| panic!("a valid design was rejected: {diagnostics:?}"))
}
