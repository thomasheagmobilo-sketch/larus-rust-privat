//! Portierung der CMSIS-DSP-Matrixfunktionen arm_mat_trans_f32, arm_mat_mult_f32, arm_mat_inverse_f32
//! (skalare Fassung wie in lib/ARM_math, ohne MVE/NEON/LOOPUNROLL). Zeilenweise abgelegt, f32.
//! `fm` = a*b+c (Feature `fma`: einfach gerundet wie GCC auf dem Cortex-M4F).
use crate::cmsis::fmc as fm; // Math_functions werden mit -O3 gebaut: fusioniert (Feature fma)

/// dst (cols x rows) = transponierte src (rows x cols)
pub fn mat_trans(src: &[f32], rows: usize, cols: usize, dst: &mut [f32]) {
    for r in 0..rows {
        for c in 0..cols {
            dst[c * rows + r] = src[r * cols + c];
        }
    }
}

/// dst (m x p) = a (m x n) * b (n x p); sum += a*b als fma-Kette
pub fn mat_mult(a: &[f32], m: usize, n: usize, b: &[f32], p: usize, dst: &mut [f32]) {
    for i in 0..m {
        for col in 0..p {
            let mut sum = 0.0f32;
            for k in 0..n {
                sum = if cfg!(feature = "mutant30") { a[i * n + k] * b[k * p + col] + sum } else { fm(a[i * n + k], b[k * p + col], sum) };
            }
            dst[i * p + col] = sum;
        }
    }
}

fn swap_rows(a: &mut [f32], n: usize, col: usize, i: usize, j: usize) {
    for w in 0..n - col {
        a.swap(i * n + col + w, j * n + col + w);
    }
}
fn scale_row(a: &mut [f32], n: usize, col: usize, v: f32, i: usize) {
    for w in 0..n - col {
        a[i * n + col + w] *= v;
    }
}
/// Gauss-Jordan wie arm_mat_inverse_f32; `src` wird veraendert. true = ARM_MATH_SUCCESS.
pub fn mat_inverse(src: &mut [f32], dst: &mut [f32], n: usize) -> bool {
    for r in 0..n {
        for c in 0..n {
            dst[r * n + c] = if r == c { 1.0 } else { 0.0 };
        }
    }
    let mut pivot: f32 = 0.0;
    let mut flag = false;
    for column in 0..n {
        let pivot_row = column;
        pivot = src[column * n + column];
        let mut selected_row = column;
        for row_nb in column + 1..n {
            let new_pivot = src[row_nb * n + column];
            if new_pivot.abs() > pivot.abs() {
                selected_row = row_nb;
                pivot = new_pivot;
            }
        }
        if pivot != 0.0 && selected_row != column {
            swap_rows(src, n, column, pivot_row, selected_row);
            swap_rows(dst, n, 0, pivot_row, selected_row);
            flag = true;
        }
        if pivot == 0.0 {
            return false; // ARM_MATH_SINGULAR
        }
        pivot = 1.0f32 / pivot;
        scale_row(src, n, column, pivot, pivot_row);
        scale_row(dst, n, 0, pivot, pivot_row);
        for row_nb in 0..pivot_row {
            pivot = src[row_nb * n + column];
            mas_rows_pair(src, dst, n, column, row_nb, pivot, pivot_row);
        }
        for row_nb in pivot_row + 1..n {
            pivot = src[row_nb * n + column];
            mas_rows_pair(src, dst, n, column, row_nb, pivot, pivot_row);
        }
    }
    if !flag && pivot == 0.0 {
        if src[..n * n].iter().all(|&v| v == 0.0) {
            return false;
        }
    }
    true
}

fn mas_rows_pair(src: &mut [f32], dst: &mut [f32], n: usize, column: usize, row_nb: usize, v: f32, pivot_row: usize) {
    // Quellzeile (pivot_row) und Zielzeile (row_nb) liegen in derselben Matrix: erst die Quellwerte kopieren
    let mut tmp = [0.0f32; 16];
    for w in 0..n - column { tmp[w] = src[pivot_row * n + column + w]; }
    for w in 0..n - column {
        src[row_nb * n + column + w] = fm(-v, tmp[w], src[row_nb * n + column + w]);
    }
    let mut tmp2 = [0.0f32; 16];
    for w in 0..n { tmp2[w] = dst[pivot_row * n + w]; }
    for w in 0..n {
        dst[row_nb * n + w] = fm(-v, tmp2[w], dst[row_nb * n + w]);
    }
}
