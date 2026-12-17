// small dense matrices and the discrete Riccati equation, for the rider's steering gains
#pragma once
#include <array>
#include <cmath>

namespace moto {

template <int R, int C> struct matrix {
    std::array<double, R * C> a{};
    double &operator()(int r, int c) { return a[r * C + c]; }
    double operator()(int r, int c) const { return a[r * C + c]; }
    static matrix eye() { matrix m; for (int i = 0; i < R && i < C; i++) m(i, i) = 1.0; return m; }
};
template <int R, int K, int C> matrix<R, C> operator*(const matrix<R, K> &x, const matrix<K, C> &y) {
    matrix<R, C> o;
    for (int r = 0; r < R; r++)
        for (int k = 0; k < K; k++) {
            double v = x(r, k);
            if (v != 0.0) for (int c = 0; c < C; c++) o(r, c) += v * y(k, c);
        }
    return o;
}
template <int R, int C> matrix<R, C> operator+(matrix<R, C> x, const matrix<R, C> &y) { for (int i = 0; i < R * C; i++) x.a[i] += y.a[i]; return x; }
template <int R, int C> matrix<R, C> operator*(matrix<R, C> x, double s) { for (double &v : x.a) v *= s; return x; }
template <int R, int C> matrix<C, R> transpose(const matrix<R, C> &x) {
    matrix<C, R> o;
    for (int r = 0; r < R; r++) for (int c = 0; c < C; c++) o(c, r) = x(r, c);
    return o;
}
// x = A^-1 B, Gaussian elimination with partial pivoting
template <int N, int C> matrix<N, C> solve(matrix<N, N> A, matrix<N, C> B) {
    for (int i = 0; i < N; i++) {
        int p = i;
        for (int r = i + 1; r < N; r++) if (std::fabs(A(r, i)) > std::fabs(A(p, i))) p = r;
        if (p != i) {
            for (int c = 0; c < N; c++) std::swap(A(i, c), A(p, c));
            for (int c = 0; c < C; c++) std::swap(B(i, c), B(p, c));
        }
        double d = A(i, i);
        if (std::fabs(d) < 1e-300) d = 1e-300;
        for (int r = 0; r < N; r++) {
            if (r == i) continue;
            double f = A(r, i) / d;
            if (f == 0.0) continue;
            for (int c = i; c < N; c++) A(r, c) -= f * A(i, c);
            for (int c = 0; c < C; c++) B(r, c) -= f * B(i, c);
        }
    }
    for (int r = 0; r < N; r++) for (int c = 0; c < C; c++) B(r, c) /= A(r, r);
    return B;
}

// gains of the steady-state discrete LQR for one input, by the structure-preserving doubling algorithm
template <int N> matrix<1, N> dlqr(const matrix<N, N> &A, const matrix<N, 1> &B, const matrix<N, N> &Q, double R) {
    matrix<N, N> Ak = A, G = (B * transpose(B)) * (1.0 / R), H = Q;
    const matrix<N, N> I = matrix<N, N>::eye();
    for (int k = 0; k < 40; k++) {
        matrix<N, N> W = I + G * H;
        matrix<N, N> V1 = solve<N, N>(W, Ak), V2 = solve<N, N>(W, G);
        matrix<N, N> dH = transpose(Ak) * H * V1;
        G = G + Ak * V2 * transpose(Ak);
        Ak = Ak * V1;
        H = H + dH;
        double n = 0.0, m = 0.0;
        for (int i = 0; i < N * N; i++) { n += std::fabs(dH.a[i]); m += std::fabs(H.a[i]); }
        if (n < 1e-11 * m) break;
    }
    matrix<1, N> BtH = transpose(B) * H;
    double d = R + (BtH * B)(0, 0);
    return (BtH * A) * (1.0 / d);
}

}  // namespace moto
