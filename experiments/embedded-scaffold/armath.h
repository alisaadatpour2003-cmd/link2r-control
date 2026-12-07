#pragma once

#ifdef __cplusplus


//#include <iostream>// do not include in MCU target
#include <vector>
#define _USE_MATH_DEFINES
#include <cmath>
#include <thread>
#include <chrono>

#define EIGEN_NO_DEBUG
#define EIGEN_DONT_PARALLELIZE
#define EIGEN_DONT_VECTORIZE
//#define EIGEN_DEFAULT_DENSE_INDEX_TYPE int
#define EIGEN_STACK_ALLOCATION_LIMIT 0
#include <Eigen/Eigen>
//#include <unsupported/Eigen/MatrixFunctions>
using namespace Eigen;

#define _pi 	3.1415926535897932384626433832795f
#define _2pi 	6.283185307179586476925286766559f
#define _1opi 	0.31830988618379067153776752674503f
#define _1o2pi 	0.15915494309189533576888376337251f
#define _2opi 	0.63661977236758134307553505349006f
#define _pio2 	1.5707963267948966192313216916398f
#define _pio3 	1.0471975511965977461542144610932f
#define _pio6 	0.52359877559829887307710723054658f
#define _2pio3 	2.0943951023931954923084289221863f
#define _3pio2 	4.7123889803846898576939650749193f
#define _3opi	0.95492965855137201461330258023509f
#define _sqr3 	1.7320508075688772935274463415059f
#define _sqr3o2 0.86602540378443864676372317075294f
#define _sqr3o3 0.57735026918962576450914878050196f
#define _sqr3o4 0.43301270189221932338186158537647f
#define _2osqr3 1.1547005383792515290182975610039f
#define _1o2 	0.5f
#define _1o3 	0.33333333333333333333333333333333f
#define _1o4 	0.25f
#define _3o4 	0.75f
#define _3o2	1.5f
#define _2o3 	0.66666666666666666666666666666667f
#define _1me	0.99999999999999999999999999999999f

struct RNG {
    uint32_t state;
    inline RNG(uint32_t seed = 0xDEADBEEFu) : state(seed) {}

    inline uint32_t splitmix32() {
        uint32_t z = (state += 0x9E3779B9u);
        z = (z ^ (z >> 16)) * 0x85ebca6bu;
        z = (z ^ (z >> 13)) * 0xc2b2ae35u;
        return z ^ (z >> 16);
    }

    inline float randu() {
        return ((float)splitmix32()) * (1.0f / 4294967296.0f);
    }

    inline float randn() {
        float u1 = randu(), u2 = randu();
        return sqrtf(-2.0f * logf(u1)) * cosf(u2 * 6.28318530718f);
    }
};

template<typename Scalar>
inline Scalar udot(const Scalar* __restrict  in1,
    const Scalar* __restrict  in2, const int& N)
{
    int i = 0;
    Scalar	r = Scalar(0);
    for (; i < N - 3; i += 4)
    {
        r += in1[i] * in2[i];
        r += in1[i + 1] * in2[i + 1];
        r += in1[i + 2] * in2[i + 2];
        r += in1[i + 3] * in2[i + 3];
    }
    for (; i < N; ++i)
        r += in1[i] * in2[i];
    return r;
}

template<typename Scalar>
inline Scalar unorm(const Scalar* __restrict  in, const int& N)
{
    int i = 0;
    Scalar	r = Scalar(0);
    for (; i < N - 3; i += 4)
    {
        r += in[i] * in[i];
        r += in[i + 1] * in[i + 1];
        r += in[i + 2] * in[i + 2];
        r += in[i + 3] * in[i + 3];
    }
    for (; i < N; ++i)
        r += in[i] * in[i];
    return std::sqrt(r);
}

template<typename Scalar>
inline void uaxpy(Scalar* __restrict out, const Scalar* __restrict in,
    const Scalar& scalar, const int& N)
{
    int i = 0;
    for (; i < N - 3; i += 4) {
        out[i] += in[i] * scalar;
        out[i + 1] += in[i + 1] * scalar;
        out[i + 2] += in[i + 2] * scalar;
        out[i + 3] += in[i + 3] * scalar;
    }
    for (; i < N; ++i)
        out[i] += in[i] * scalar;
}

template<typename Scalar>
inline void uscal(Scalar* __restrict out,
    const Scalar& scalar, const int& N)
{
    int i = 0;
    for (; i < N - 3; i += 4) {
        out[i] *= scalar;
        out[i + 1] *= scalar;
        out[i + 2] *= scalar;
        out[i + 3] *= scalar;
    }
    for (; i < N; ++i)
        out[i] *= scalar;
}

template <typename MatrixType1, typename MatrixType2, typename MatrixType3>
inline void muldd(MatrixType3& __restrict out,
    const MatrixType1& __restrict leftMat, const MatrixType2& __restrict rightMat) {
    constexpr int rows1 = MatrixType1::RowsAtCompileTime;
    constexpr int N = MatrixType1::ColsAtCompileTime;
    constexpr int cols2 = MatrixType2::ColsAtCompileTime;
    using Scalar = typename MatrixType1::Scalar;
    const Eigen::Matrix<Scalar, N, rows1> leftMatCW = leftMat.transpose();
    for (int j = 0; j < cols2; j++) {
        for (int i = 0; i < rows1; i++) {
            out(i, j) = udot(&leftMatCW(0, i), &rightMat(0, j), N);
        }
    }
}

template <typename MatrixType1, typename MatrixType2, typename MatrixType3>
inline void muldtd(MatrixType3& __restrict out,
    const MatrixType1& __restrict leftMat, const MatrixType2& __restrict rightMat) {
    constexpr int N = MatrixType1::RowsAtCompileTime;
    constexpr int rows1 = MatrixType1::ColsAtCompileTime;
    constexpr int cols2 = MatrixType2::ColsAtCompileTime;
    using Scalar = typename MatrixType1::Scalar;
    for (int j = 0; j < cols2; j++) {
        for (int i = 0; i < rows1; i++) {
            out(i, j) = udot(&leftMat(0, i), &rightMat(0, j), N);
        }
    }
}

template <typename MatrixType1, typename MatrixType2, typename MatrixType3>
inline void mulud(MatrixType3& __restrict out,
    const MatrixType1& __restrict leftMat, const MatrixType2& __restrict rightMat) {
    constexpr int rows1 = MatrixType1::RowsAtCompileTime;
    constexpr int N = MatrixType1::ColsAtCompileTime;
    constexpr int cols2 = MatrixType2::ColsAtCompileTime;
    using Scalar = typename MatrixType1::Scalar;
    const Eigen::Matrix<Scalar, N, rows1> leftMatCW = leftMat.transpose();
    for (int j = 0; j < cols2; j++) {
        for (int i = 0; i < rows1; i++) {
            out(i, j) = udot(&leftMatCW(i, i), &rightMat(i, j), N-i);
        }
    }
}

template <typename MatrixType1, typename MatrixType2, typename MatrixType3>
inline void mulutd(MatrixType3& __restrict out,
    const MatrixType1& __restrict leftMat, const MatrixType2& __restrict rightMat) {
    constexpr int N = MatrixType1::RowsAtCompileTime;
    constexpr int rows1 = MatrixType1::ColsAtCompileTime;
    constexpr int cols2 = MatrixType2::ColsAtCompileTime;
    using Scalar = typename MatrixType1::Scalar;
    for (int j = 0; j < cols2; j++) {
        for (int i = 0; i < rows1; i++) {
            out(i, j) = udot(&leftMat(i, i), &rightMat(i, j), N - i);
        }
    }
}

template <typename MatrixTypeA, typename MatrixTypeX>
inline void UpLeftSolve(const MatrixTypeA& A, MatrixTypeX& X)
{
    using Scalar = typename MatrixTypeA::Scalar;
    constexpr int cols = MatrixTypeA::ColsAtCompileTime;
    constexpr int rows = MatrixTypeA::RowsAtCompileTime;
    constexpr int xcols = MatrixTypeX::ColsAtCompileTime;
    for (int i = cols - 1; i >= 0; --i) {
        Scalar g = Scalar(1) / A(i, i);
        for (int j = 0; j < xcols; ++j) {
            X(i, j) *= g;
            uaxpy(&X(0, j), &A(0, i), -X(i, j), i);
        }
    }
}

template <typename MatrixTypeA, typename MatrixTypeX>
inline void UpTrLeftSolve(const MatrixTypeA& A, MatrixTypeX& X)
{
    using Scalar = typename MatrixTypeA::Scalar;
    constexpr int cols = MatrixTypeA::ColsAtCompileTime;
    constexpr int rows = MatrixTypeA::RowsAtCompileTime;
    constexpr int xcols = MatrixTypeX::ColsAtCompileTime;
    for (int i = 0; i < cols; ++i) {
        Scalar g = Scalar(1) / A(i, i);
        for (int j = 0; j < xcols; ++j) {
            X(i, j) -= udot(&X(0, j), &A(0, i), i);
            X(i, j) *= g;
        }
    }
}

template <typename MatrixTypeA>
inline void QR(MatrixTypeA& A)
{
    using Scalar = typename MatrixTypeA::Scalar;
    constexpr int cols = MatrixTypeA::ColsAtCompileTime;
    constexpr int rows = MatrixTypeA::RowsAtCompileTime;
    for (int i = 0; i < cols; ++i) {
        int N = rows - i;
        Scalar r = unorm(&A(i, i), N);
        if (r == Scalar(0)) continue;
        Scalar x1 = A(i, i);
        Scalar t = Scalar(-1) / (r * (r + std::abs(x1)));
        if (x1 >= Scalar(0)) A(i, i) += r;
        else A(i, i) -= r;
        for (int j = i + 1; j < cols; ++j) {
            Scalar g = udot(&A(i, i), &A(i, j), N) * t;
            uaxpy(&A(i, j), &A(i, i), g, N);
        }
        A(i, i) = (x1 >= Scalar(0)) ? -r : r;
    }
}

template <typename MatrixTypeA, typename MatrixTypeX>
inline void QRSolve(MatrixTypeA& A, MatrixTypeX& X)
{
    using Scalar = typename MatrixTypeA::Scalar;
    constexpr int cols = MatrixTypeA::ColsAtCompileTime;
    constexpr int rows = MatrixTypeA::RowsAtCompileTime;
    constexpr int xcols = MatrixTypeX::ColsAtCompileTime;
    for (int i = 0; i < cols; ++i) {
        int N = rows - i;
        Scalar r = unorm(&A(i, i), N);
        if (r == Scalar(0)) continue;
        Scalar x1 = A(i, i);
        Scalar t = Scalar(-1) / (r * (r + std::abs(x1)));
        if (x1 >= Scalar(0)) A(i, i) += r;
        else A(i, i) -= r;
        for (int j = 0; j < xcols; ++j) {
            Scalar g = udot(&A(i, i), &X(i, j), N) * t;
            uaxpy(&X(i, j), &A(i, i), g, N);
        }
        for (int j = i + 1; j < cols; ++j) {
            Scalar g = udot(&A(i, i), &A(i, j), N) * t;
            uaxpy(&A(i, j), &A(i, i), g, N);
        }
        A(i, i) = (x1 >= Scalar(0)) ? -r : r;
    }
    for (int i = cols - 1; i >= 0; --i) {
        Scalar g = Scalar(1) / A(i, i);
        for (int j = 0; j < xcols; ++j) {
        X(i, j) *= g;
        uaxpy(&X(0, j), &A(0, i), -X(i, j), i);
        }
    }
}

template <typename MatrixTypeA>
inline void LDLT_(MatrixTypeA& A)
{
    using Scalar = typename MatrixTypeA::Scalar;
    constexpr int cols = MatrixTypeA::ColsAtCompileTime;
    constexpr int rows = MatrixTypeA::RowsAtCompileTime;
    for (int i = 0; i < cols - 1; i++) {
        Scalar d = A(i, i);
        Scalar id = Scalar(1) / d;
        int j = i + 1;
        int N = rows - j;
        uscal(&A(j, i), id, N);
        for (; j < rows; j++) {
            Scalar t = -d * A(j, i);
            N = rows - j;
            uaxpy(&A(j, j), &A(j, i), t, N);
        }
    }
}

template <typename MatrixTypeA>
inline void LU(MatrixTypeA& A)
{
    using Scalar = typename MatrixTypeA::Scalar;
    constexpr int cols = MatrixTypeA::ColsAtCompileTime;
    constexpr int rows = MatrixTypeA::RowsAtCompileTime;
    for (int i = 0; i < cols - 1; i++) {
        Scalar d = A(i, i);
        Scalar id = Scalar(1) / d;
        int j = i + 1;
        int N = rows - j;
        uscal(&A(j, i), id, N);
        for (int k = j; k < cols; k++) {
            Scalar t = -A(i, k);
            uaxpy(&A(j, k), &A(j, i), t, N);
        }
    }
}

template <typename MatrixTypeA, typename MatrixTypeX>
inline void LDLTSolve(MatrixTypeA& A, MatrixTypeX& X)
{
    using Scalar = typename MatrixTypeA::Scalar;
    constexpr int cols = MatrixTypeA::ColsAtCompileTime;
    constexpr int rows = MatrixTypeA::RowsAtCompileTime;
    constexpr int xcols = MatrixTypeX::ColsAtCompileTime;
    for (int i = 0; i < rows ; ++i) {
        Scalar d = A(i, i);
        A(i, i) = Scalar(1) / d;
        int j = i + 1;
        int N = rows - j;
        if (N > 0) {
            uscal(&A(j, i), A(i, i), N);
            for (; j < rows; ++j) {
                Scalar t = -d * A(j, i);
                N = rows - j;
                uaxpy(&A(j, j), &A(j, i), t, N);
            }
        }
    }
    for (int i = 0; i < rows - 1; ++i) {
        int k = i + 1;
        int N = rows - k;
        for (int j = 0; j < xcols; ++j) {
            uaxpy(&X(k, j), &A(k, i), -X(i, j), N);
        }
    }
    for (int i = rows - 1; i >= 0; --i) {
        int k = i + 1;
        int N = rows - k;
        Scalar g = A(i, i);
        for (int j = 0; j < xcols; ++j) {
            X(i, j) *= g;
            X(i, j) -= udot(&A(k, i), &X(k, j), N);
        }
    }
}

template <typename Matrix>
inline void expm44(Matrix& N, const Matrix& X) {
    using Scalar = typename Matrix::Scalar;
    Matrix S, D, T;
    N.setIdentity();
    D.setIdentity();
    S = X;
    T.noalias() = S * Scalar(1.0 / 2.0);   N += T;  D -= T;
    muldd(S, S, X);
    T.noalias() = S * Scalar(3.0 / 28.0);  N += T;  D += T;
    muldd(S, S, X);
    T.noalias() = S * Scalar(1.0 / 84.0); N += T;  D -= T;
    muldd(S, S, X);
    T.noalias() = S * Scalar(1.0 / 1680.0); N += T;  D += T;
    QRSolve(D, N);
}

template <typename Matrix>
inline void phim44(Matrix& N, const Matrix& X) {
    using Scalar = typename Matrix::Scalar;
    Matrix S, D, T;
    N.setIdentity();
    D.setIdentity();
    S = X;
    T.noalias() = S * Scalar(1.0 / 18.0); N += T;
    T.noalias() = S * Scalar(4.0 / 9.0);  D -= T;
    muldd(S, S, X);
    T.noalias() = S * Scalar(1.0 / 36.0); N += T;
    T.noalias() = S * Scalar(1.0 / 12.0); D += T;
    muldd(S, S, X);
    T.noalias() = S * Scalar(1.0 / 756.0); N += T;
    T.noalias() = S * Scalar(1.0 / 126.0); D -= T;
    muldd(S, S, X);
    T.noalias() = S * Scalar(1.0 / 15120.0); N += T;
    T.noalias() = S * Scalar(1.0 / 3024.0);  D += T;
    QRSolve(D, N);
}

template<typename matA, typename matB, typename scalar>
inline void c2d(const matA& A, const matB& B, matA& Ad, matB& Bd, scalar Ts) {
    Ad.noalias() = (A * Ts).exp();
    Bd.noalias() = A.colPivHouseholderQr().solve((Ad - matA::Identity()) * B);
}

template<typename matA, typename matB, typename scalar>
inline void c2d44(const matA& A, const matB& B, matA& Ad, matB& Bd, scalar Ts) {
    matA AT;
    AT.noalias() = A * Ts;
    expm44(Ad, AT);
    matA phi;
    scalar Fs = scalar(1.0) * Ts;
    phim44(phi, AT);
    Bd.noalias() = (phi * B) * Fs;
}

template<typename matA, typename matB, typename scalar>
inline void c2d10(const matA& A, const matB& B, matA& Ad, matB& Bd, scalar Ts) {
    Ad.noalias() = A * Ts;
    Ad.diagonal().array() += scalar(1);
    Bd.noalias() = B * Ts;
}

template<typename MatrixA, typename MatrixC, typename MatrixQ,
    typename MatrixR, typename MatrixP, typename MatrixK>
inline void FPKF(
    const MatrixA& A,
    const MatrixC& C,
    const MatrixQ& Q,
    const MatrixR& R,
    MatrixP& P,
    MatrixK& K,
    int Niter = 1)
{
    using Scalar = typename MatrixA::Scalar;
    MatrixK Ct = C.transpose();
    MatrixA At = A.transpose();
    for (int k = 0; k < Niter; ++k) {
        MatrixA PAt;
        muldtd(PAt, P, At);
        muldtd(P, At, PAt);
        P += Q;
        MatrixK PCt;
        MatrixR S;
        muldtd(PCt, P, Ct);
        muldtd(S, Ct, PCt);
        S += R;
        MatrixC CP = PCt.transpose();
        MatrixC KT = CP;
        LDLTSolve(S,KT);
        K = KT.transpose();
        MatrixP KCP;
        muldtd(KCP, KT, CP);
        P -= KCP;
        P = Scalar(0.5) * (P + P.transpose());
    }
}

template<typename MatrixA, typename MatrixC, typename MatrixQ,
    typename MatrixR, typename MatrixP, typename MatrixK>
inline void SRKF(
    const MatrixA& A,
    const MatrixC& C,
    const MatrixQ& Uq,
    const MatrixR& Ur,
    MatrixP& Up,
    MatrixK& K,
    int Niter = 1)
{
    using Scalar = typename MatrixA::Scalar;
    constexpr int Nx = MatrixQ::RowsAtCompileTime;
    constexpr int Ny = MatrixR::RowsAtCompileTime;
    Matrix<Scalar, Nx * 2, Nx> Tall;
    Matrix<Scalar, Ny + Nx, Ny + Nx> Big;
    auto Tu = Tall.template block<Nx, Nx>(0, 0);
    auto Td = Tall.template block<Nx, Nx>(Nx, 0);
    auto Blu = Big.template block<Ny, Ny>(0, 0);
    auto Bld = Big.template block<Nx, Ny>(Ny, 0);
    auto Bru = Big.template block<Ny, Nx>(0, Ny);
    auto Brd = Big.template block<Nx, Nx>(Ny, Ny);
    MatrixK Ct = C.transpose();
    MatrixA At = A.transpose();
    for (int k = 0; k < Niter; ++k) {
        Tu = Uq;
        mulud(Td, Up, At);
        QR(Tall);
        Blu = Ur;
        mulud(Bld, Tu, Ct);
        Bru.setZero();
        Brd = Tu;
        QR(Big);
        UpLeftSolve(Blu, Bru);
        K = Bru.transpose();
        Up = Brd;
    }
}

template<typename MatrixA, typename MatrixC, typename MatrixQ,
    typename MatrixR, typename MatrixP, typename MatrixK>
inline void SDAKF(
    const MatrixA& A,
    const MatrixC& C,
    const MatrixQ& Q,
    const MatrixR& R,
    MatrixP& P,
    MatrixK& K,
    int Niter = 1)
{
    using Scalar = typename MatrixA::Scalar;
    constexpr int Nx = MatrixQ::RowsAtCompileTime;
    constexpr int Ny = MatrixR::RowsAtCompileTime;
    MatrixP H = Q;
    P = Q;
    MatrixC RC = C;
    MatrixR R0 = R;
    LDLTSolve(R0,RC);
    MatrixP G0;
    muldtd(G0,C,RC);
    MatrixP G = G0;
    MatrixA M = A.transpose();
    MatrixA Mt;
    MatrixP IGH;
    Matrix<Scalar, Nx, Nx * 2> Fat;
    auto X = Fat.template block<Nx, Nx>(0, 0);
    auto Y = Fat.template block<Nx, Nx>(0, Nx);
    for (int k = 0; k < Niter; ++k) {
        G = Scalar(0.5) * (G + G.transpose());
        H = Scalar(0.5) * (H + H.transpose());
        muldtd(IGH, G, H);
        IGH.diagonal().array() += 1;
        X = M;
        Y = G;
        QRSolve(IGH, Fat);
        Mt = M.transpose();
        MatrixP temp;
        muldtd(temp, Mt, Y);
        muldd(temp, temp, Mt);
        G += temp;
        muldtd(temp, M, H);
        muldd(temp, temp, X);
        H += temp;
        muldd(M, M, X);
        MatrixP dP = (H - P).array().square();
        P = H;
        if (dP.maxCoeff() == Scalar(0))break;
    }
    MatrixP PG;
    muldtd(PG, H, G0);
    PG.diagonal().array() += Scalar(1);
    QRSolve(PG, H);
    muldd(RC,RC, H);
    K = RC.transpose();
}

constexpr size_t COS_SIZE = 1024;
constexpr size_t ATAN_SIZE = 1024;

constexpr float PI = 3.14159265358979323846f;
constexpr float PIO2 = PI * 0.5f;

constexpr float DX_COS = PIO2 / float(COS_SIZE);
constexpr float INV_DX_COS = 1.0f / DX_COS;
constexpr float DX_ATAN = 1.0f / float(ATAN_SIZE);
constexpr float INV_DX_ATAN = 1.0f / DX_ATAN;

constexpr unsigned ilog2u(size_t n) { unsigned k = 0; while (n > 1) { n >>= 1; ++k; } return k; }
constexpr unsigned COS_BIT = ilog2u(COS_SIZE);
constexpr uint32_t COS_QMASK = uint32_t(COS_SIZE + (COS_SIZE << 1));
constexpr uint32_t COS_MASK = uint32_t(COS_SIZE - 1);
constexpr uint32_t ATAN_MASK = uint32_t(ATAN_SIZE - 1);

constexpr float cos_approx_0_pio2(float x) {
    const float c12 = 1.0f / 479001600.0f;
    const float c10 = -1.0f / 3628800.0f;
    const float c8 = 1.0f / 40320.0f;
    const float c6 = -1.0f / 720.0f;
    const float c4 = 1.0f / 24.0f;
    const float c2 = -0.5f;

    const float x2 = x * x;
    const float p = (((((c12 * x2 + c10) * x2 + c8) * x2 + c6) * x2 + c4) * x2 + c2);
    return 1.0f + x2 * p;
}

constexpr float atan_approx_0_1(float x) {
    const float pi4 = 0.7853981633974483f;
    const float c1 = -1.0f / 3.0f;
    const float c2 = 1.0f / 5.0f;
    const float c3 = -1.0f / 7.0f;
    const float c4 = 1.0f / 9.0f;
    const float c5 = -1.0f / 11.0f;
    const float c6 = 1.0f / 13.0f;
    const float c7 = -1.0f / 15.0f;
    const float c8 = 1.0f / 17.0f;
    auto poly = [&](float z) {
        float z2 = z * z;
        return z * ((((((((c8 * z2 + c7) * z2 + c6) * z2 + c5) * z2 + c4) * z2 + c3) * z2 + c2) * z2 + c1) * z2 + 1.0f);
    };
    float a = poly(x);
    float y = (x - 1.0f) / (x + 1.0f);
    float b = pi4 + poly(y);
    if (x < 0.5f) return a;
    if (x >= 0.5f) return b;
}


template<std::size_t N>
constexpr std::array<float, N + 1> make_cos_tab() {
    std::array<float, N + 1> a{};
    for (std::size_t i = 0; i <= N; ++i) {
        float arg = float(i) * (PIO2 / float(N));
        a[i] = cos_approx_0_pio2(arg);
    }
    return a;
}
template<std::size_t N>
constexpr std::array<float, N + 1> make_atan_tab() {
    std::array<float, N + 1> a{};
    for (std::size_t i = 0; i <= N; ++i) {
        float arg = float(i) * (1.0f / float(N));
        a[i] = atan_approx_0_1(arg);
    }
    return a;
}
template<std::size_t N>
constexpr std::array<float, N + 1> make_datan_tab() {
    std::array<float, N + 1> a{};
    for (std::size_t i = 0; i <= N; ++i) {
        float arg = float(i) * (1.0f / float(N));
        a[i] = 1.0f / (arg * arg + 1.0f);
    }
    return a;
}

alignas(64) inline constexpr auto cos_tab = make_cos_tab<COS_SIZE>();
alignas(64) inline constexpr auto atan_tab = make_atan_tab<ATAN_SIZE>();
alignas(64) inline constexpr auto datan_tab = make_datan_tab<ATAN_SIZE>();

inline void cost_sint(float arg, float& cout, float& sout)
{
    float args = arg * INV_DX_COS + 0.5f;
    int   integer = (int)args - (args < 0.0f);
    arg -= float(integer) * DX_COS;

    int index1 = integer & COS_MASK;
    int index2 = int(COS_SIZE) - index1;
    int quadrant = (integer & COS_QMASK) >> COS_BIT;

    float co, so;
    switch (quadrant) {
    case 0: co = cos_tab[index1]; so = cos_tab[index2]; break;
    case 1: co = -cos_tab[index2]; so = cos_tab[index1]; break;
    case 2: co = -cos_tab[index1]; so = -cos_tab[index2]; break;
    default:co = cos_tab[index2]; so = -cos_tab[index1]; break;
    }
    cout = co - so * arg;
    sout = so + co * arg;
}

inline float atan2t(float y, float x)
{
    if (x == 0.0f && y == 0.0f) return 0.0f;
    auto idx = [](float t)->int { return int(t * INV_DX_ATAN + 0.5f); };

    if (y < x) {
        if (y > -x) {
            if (y > 0.0f) { float a = y / x; int i = idx(a); float e = a - i * DX_ATAN;
            return  atan_tab[i] + datan_tab[i] * e; }
            else { float a = -y / x; int i = idx(a); float e = a - i * DX_ATAN;
            return -atan_tab[i] - datan_tab[i] * e; }
        }
        else {
            if (x > 0.0f) { float a = -x / y; int i = idx(a); float e = a - i * DX_ATAN;
            return -PIO2 + atan_tab[i] + datan_tab[i] * e; }
            else { float a = x / y; int i = idx(a); float e = a - i * DX_ATAN;
            return -PIO2 - atan_tab[i] - datan_tab[i] * e; }
        }
    }
    else {
        if (y > -x) {
            if (x > 0.0f) { float a = x / y; int i = idx(a); float e = a - i * DX_ATAN;
            return  PIO2 - atan_tab[i] - datan_tab[i] * e; }
            else { float a = -x / y; int i = idx(a); float e = a - i * DX_ATAN;
            return  PIO2 + atan_tab[i] + datan_tab[i] * e; }
        }
        else {
            if (y > 0.0f) { float a = -y / x; int i = idx(a); float e = a - i * DX_ATAN;
            return   PI - atan_tab[i] - datan_tab[i] * e; }
            else { float a = y / x; int i = idx(a); float e = a - i * DX_ATAN;
            return  -PI + atan_tab[i] + datan_tab[i] * e; }
        }
    }
}

template<typename T>
inline T wrap2pi(T arg)
{
    return arg - (T(((int)(arg * _1o2pi + _1o2)) - (arg < -_pi))) * _2pi;
}

template<typename T>
inline T wrap(T arg, T length)
{
    return arg - (T((int)(arg / length + T(0.5)) - (arg < -T(0.5) * length))) * length;
}

template<typename T>
inline T wrap2pifst(T arg)
{
    return arg + ((arg < -_pi) - (arg > _pi)) * _2pi;
}

template<typename T>
inline T sign(T input)
{
    return T((input > T(0.0)) - (input < T(0.0)));
}

inline const Matrix<float, 2, 3> abc2xyMat =
(Matrix<float, 2, 3>() <<
    2.0f / 3.0f, -1.0f / 3.0f, -1.0f / 3.0f,
    0.0f, 1.0f / sqrtf(3.0f), -1.0f / sqrtf(3.0f)
    ).finished();

inline const Matrix<float, 3, 2> xy2abcMat =
(Matrix<float, 3, 2>() <<
    1.0f, 0.0f,
    -0.5f, sqrtf(3.0f) / 2.0f,
    -0.5f, -sqrtf(3.0f) / 2.0f
    ).finished();

inline Vector2f rotate2D(const Vector2f& v, float theta)
{
    float c, s;
    cost_sint(theta, c, s);
    return Vector2f{
        c * v.x() - s * v.y(),
        s * v.x() + c * v.y()
    };
}

inline Vector2f xy2polar(const Vector2f& xy)
{
    float r = sqrtf(xy.x() * xy.x() + xy.y() * xy.y());
    float theta = atan2t(xy.y(), xy.x());
    return { r, theta };
}

inline Vector2f polar2xy(const Vector2f& pol)
{
    float c, s;
    cost_sint(pol.y(), c, s);
    float x = c * pol.x();
    float y = s * pol.x();
    return { x , y };
}

#endif
