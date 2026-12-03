
#[cfg(any(test, feature = "umr-copy-test"))]
pub mod umr_copy_elision_tests {
    use super::*;

    #[cfg_attr(test, test)]
    pub fn copy_elision_matches_in_place_bits() {
        // Indefinite symmetric, upper triangular; nontrivial permutations and
        // repeated calls exercise persistent fwork and complete output writes.
        let a = CscMatrix::new(3, 3, vec![0, 1, 3, 6],
            vec![0, 0, 1, 0, 1, 2], vec![4.0, 0.25, -3.0, 0.125, -0.5, 2.0]);
        for perm in [vec![0, 1, 2], vec![2, 0, 1], vec![1, 2, 0]] {
            let mut opts = QDLDLSettings::<f64>::default();
            opts.perm = Some(perm);
            let mut factor = QDLDLFactorisation::new(&a, Some(opts)).unwrap();
            for rhs in [[0.0, -0.0, 1.0], [1e-200, -1e200, 0.75], [3.0, 4.0, -5.0]] {
                let mut old = rhs;
                factor.solve(&mut old);
                let mut new = [f64::NAN; 3];
                factor.solve_into(&mut new, &rhs);
                assert_eq!(old.map(f64::to_bits), new.map(f64::to_bits));
            }
        }
    }
}
