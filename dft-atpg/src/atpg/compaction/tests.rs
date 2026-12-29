use super::*;
use crate::sim::{ShiftPattern, Tri};

fn pattern(text: &str) -> Pattern {
    Pattern::new(
        text.chars()
            .map(|character| match character {
                '0' => Tri::Zero,
                '1' => Tri::One,
                'X' => Tri::Unknown,
                other => panic!("{other:?} is not a value"),
            })
            .collect::<Vec<_>>(),
    )
}

fn text(pattern: &Pattern) -> String {
    pattern.values().iter().map(Tri::to_string).collect()
}

#[test]
fn splitmix64_advances_by_its_constant_and_mixes_the_state() {
    // The first two words from state 0, by the definition of the paper.
    let mut state = 0;
    assert_eq!(splitmix64(&mut state), 0xE220_A839_7B1D_CDAF);
    assert_eq!(splitmix64(&mut state), 0x6E78_9E6A_A1B9_65F4);
    assert_eq!(state, 0x9E37_79B9_7F4A_7C15u64.wrapping_mul(2));
    // The low bits the fill reads: 1, 0, 1, 0 from seed 0, and 1, 1, 0, 1
    // from seed 1.
    for (seed, bits) in [(0, "1010"), (1, "1101")] {
        let mut state = seed;
        let read: String = (0..4)
            .map(|_| char::from(b'0' + (splitmix64(&mut state) & 1) as u8))
            .collect();
        assert_eq!(read, bits);
    }
}

#[test]
fn the_fill_changes_the_x_values_and_nothing_else() {
    assert_eq!(text(&complete(&pattern("1X0X"), Fill::Zero, 7)), "1000");
    assert_eq!(text(&complete(&pattern("XXX"), Fill::Zero, 0)), "000");
    // Random: the X values of the cube at index `i` read the low bits of
    // SplitMix64 from `seed + i`, in input order.
    assert_eq!(text(&complete(&pattern("XXX"), Fill::Random(0), 0)), "101");
    assert_eq!(text(&complete(&pattern("XXX"), Fill::Random(0), 1)), "110");
    assert_eq!(
        text(&complete(&pattern("1X0X"), Fill::Random(0), 0)),
        "1100"
    );
    assert_eq!(text(&complete(&pattern("XXX"), Fill::Random(1), 0)), "110");
    // A cube without an X is its own completion.
    assert_eq!(complete(&pattern("01"), Fill::Random(3), 9), pattern("01"));
}

#[test]
fn the_merge_is_the_union_of_two_compatible_cubes_and_nothing_otherwise() {
    assert_eq!(
        merge(&pattern("1X0"), &pattern("X1X")),
        Some(pattern("110"))
    );
    assert_eq!(
        merge(&pattern("XXX"), &pattern("01X")),
        Some(pattern("01X"))
    );
    assert_eq!(
        merge(&pattern("01X"), &pattern("XXX")),
        Some(pattern("01X"))
    );
    assert_eq!(merge(&pattern("1X0"), &pattern("0XX")), None);
    assert_eq!(merge(&pattern("10"), &pattern("1")), None);
    // Over every pair of cubes on two inputs: the merge is symmetric, and
    // it exists exactly when no input is assigned by both to different
    // values.
    for left in ["00", "01", "0X", "10", "11", "1X", "X0", "X1", "XX"] {
        for right in ["00", "01", "0X", "10", "11", "1X", "X0", "X1", "XX"] {
            let compatible = left
                .chars()
                .zip(right.chars())
                .all(|(x, y)| x == 'X' || y == 'X' || x == y);
            let merged = merge(&pattern(left), &pattern(right));
            assert_eq!(merged.is_some(), compatible, "{left} {right}");
            assert_eq!(merged, merge(&pattern(right), &pattern(left)));
            if let Some(merged) = merged {
                let expected: String = left
                    .chars()
                    .zip(right.chars())
                    .map(|(x, y)| if x == 'X' { y } else { x })
                    .collect();
                assert_eq!(text(&merged), expected);
            }
        }
    }
}

#[test]
fn a_cube_merges_into_the_open_cube_until_it_is_full_or_refused() {
    let mut cubes = Cubes::default();
    // `0X` is open and takes `X1`, which fills it.
    assert_eq!(cubes.add(pattern("0X")), 0);
    assert_eq!(cubes.add(pattern("X1")), 0);
    assert_eq!(text(cubes.get(0)), "01");
    // Nothing is open, so `X0` starts a cube...
    assert_eq!(cubes.add(pattern("X0")), 1);
    // ...which takes `1X`.
    assert_eq!(cubes.add(pattern("1X")), 1);
    assert_eq!(text(cubes.get(1)), "10");
    // `X1` opens a cube that refuses `X0`: the open cube is closed and
    // `X0` opens the next one.
    assert_eq!(cubes.add(pattern("X1")), 2);
    assert_eq!(cubes.add(pattern("X0")), 3);
    // An all-X cube joins whichever cube is open and changes nothing.
    assert_eq!(cubes.add(pattern("XX")), 3);
    assert_eq!(text(cubes.get(3)), "X0");
    // A cube without an X is never open: after `10`, `11` starts a cube.
    let mut cubes = Cubes::default();
    assert_eq!(cubes.add(pattern("10")), 0);
    assert_eq!(cubes.add(pattern("11")), 1);
    let filled = cubes.finish(Fill::Zero);
    let texts: Vec<String> = filled.iter().map(text).collect();
    assert_eq!(texts, ["10", "11"]);
}

#[test]
fn finishing_completes_every_cube_by_its_position() {
    let mut cubes = Cubes::default();
    for cube in ["0XX", "1XX"] {
        cubes.add(pattern(cube));
    }
    let filled = cubes.finish(Fill::Random(0));
    let texts: Vec<String> = filled.iter().map(text).collect();
    // Seed 0 reads 1, 0 at index 0 and 1, 1 at index 1.
    assert_eq!(texts, ["010", "111"]);
    assert!(Cubes::<Pattern>::default().finish(Fill::Zero).is_empty());
}

fn shift(load: &str, pushed: &str) -> ShiftPattern {
    ShiftPattern::new(pattern(load)).with_pushed_out(pattern(pushed).values().to_vec())
}

#[test]
fn shift_cubes_merge_over_the_load_and_the_pushed_out_bits() {
    let merged = shift("1X", "X0").merged(&shift("X0", "1X"));
    assert_eq!(merged, Some(shift("10", "10")));
    // A disagreement in either part refuses.
    assert_eq!(shift("1X", "X").merged(&shift("0X", "X")), None);
    assert_eq!(shift("XX", "1").merged(&shift("XX", "0")), None);
    // No pushed-out bits are all X, from either side.
    assert_eq!(
        shift("1X", "").merged(&shift("X0", "1")),
        Some(shift("10", "1"))
    );
    assert_eq!(
        shift("1X", "1").merged(&shift("X0", "")),
        Some(shift("10", "1"))
    );
    assert_eq!(shift("1X", "01").merged(&shift("X0", "0")), None);
}

#[test]
fn a_shift_cube_is_filled_as_one_vector_the_load_first() {
    for fill in [Fill::Zero, Fill::Random(0), Fill::Random(1)] {
        let whole = complete(&pattern("XXXX"), fill, 2);
        let split = shift("XX", "XX").completed(fill, 2);
        let mut values = split.pattern().values().to_vec();
        values.extend_from_slice(split.pushed_out());
        assert_eq!(values, whole.values());
    }
    assert!(shift("10", "X").holds_unknown());
    assert!(!shift("10", "1").holds_unknown());
}
