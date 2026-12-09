#include "stdafx.h"
#include <C:\eigen\eigen-3.4.0\unsupported\Eigen\MatrixFunctions>
constexpr float pi = 3.1415926535897932384626433832795f;
constexpr float pi2 = 6.283185307179586476925286766559f;
constexpr float inf = 100000000000000000000000.0f;

template<int N, typename Func>
inline void vector_op(float* out, const float* in1, const float* in2, float& acc, Func f) {
	Eigen::Map<Eigen::Vector<float, N>> vo(out);
	Eigen::Map<const Eigen::Vector<float, N>> vi1(in1);
	Eigen::Map<const Eigen::Vector<float, N>> vi2(in2);
	f(vo, vi1, vi2, acc);  // f can ignore unused args
}

template<typename Func>
inline void uvop(float* out, const float* in1, const float* in2, float& acc, int N, Func f) {
	do {
		switch (N) {
		case 0: return;
		case 1:  vector_op<1>(out, in1, in2, acc, f); return;
		case 2:  vector_op<2>(out, in1, in2, acc, f); return;
		case 3:  vector_op<3>(out, in1, in2, acc, f); return;
		case 4:  vector_op<4>(out, in1, in2, acc, f); return;
		case 5:  vector_op<5>(out, in1, in2, acc, f); return;
		case 6:  vector_op<6>(out, in1, in2, acc, f); return;
		case 7:  vector_op<7>(out, in1, in2, acc, f); return;
		case 8:  vector_op<8>(out, in1, in2, acc, f); return;
		case 9:  vector_op<9>(out, in1, in2, acc, f); return;
		case 10: vector_op<10>(out, in1, in2, acc, f); return;
		case 11: vector_op<11>(out, in1, in2, acc, f); return;
		case 12: vector_op<12>(out, in1, in2, acc, f); return;
		case 13: vector_op<13>(out, in1, in2, acc, f); return;
		case 14: vector_op<14>(out, in1, in2, acc, f); return;
		case 15: vector_op<15>(out, in1, in2, acc, f); return;
		case 16: vector_op<16>(out, in1, in2, acc, f); return;
		case 17: vector_op<17>(out, in1, in2, acc, f); return;
		case 18: vector_op<18>(out, in1, in2, acc, f); return;
		case 19: vector_op<19>(out, in1, in2, acc, f); return;
		case 20: vector_op<20>(out, in1, in2, acc, f); return;
		case 21: vector_op<21>(out, in1, in2, acc, f); return;
		case 22: vector_op<22>(out, in1, in2, acc, f); return;
		case 23: vector_op<23>(out, in1, in2, acc, f); return;
		case 24: vector_op<24>(out, in1, in2, acc, f); return;
		case 25: vector_op<25>(out, in1, in2, acc, f); return;
		case 26: vector_op<26>(out, in1, in2, acc, f); return;
		case 27: vector_op<27>(out, in1, in2, acc, f); return;
		case 28: vector_op<28>(out, in1, in2, acc, f); return;
		case 29: vector_op<29>(out, in1, in2, acc, f); return;
		case 30: vector_op<30>(out, in1, in2, acc, f); return;
		case 31: vector_op<31>(out, in1, in2, acc, f); return;
		default:
			vector_op<32>(out, in1, in2, acc, f);
			N -= 32;
			out += 32;
			in1 += 32;
			in2 += 32;
		}
	} while (N > 0);
}

template<int N, typename Func>
inline void reduction_op(const float* in1, float& acc, Func f) {
	Eigen::Map<const Eigen::Vector<float, N>> vi1(in1);
	f(vi1, acc);  // f can ignore unused args
}

template<typename Func>
inline void uvred(const float* in1, float& acc, int N, Func f) {
	do {
		switch (N) {
		case 0: return;
		case 1:  reduction_op<1>(in1, acc, f); return;
		case 2:  reduction_op<2>(in1, acc, f); return;
		case 3:  reduction_op<3>(in1, acc, f); return;
		case 4:  reduction_op<4>(in1, acc, f); return;
		case 5:  reduction_op<5>(in1, acc, f); return;
		case 6:  reduction_op<6>(in1, acc, f); return;
		case 7:  reduction_op<7>(in1, acc, f); return;
		case 8:  reduction_op<8>(in1, acc, f); return;
		case 9:  reduction_op<9>(in1, acc, f); return;
		case 10: reduction_op<10>(in1, acc, f); return;
		case 11: reduction_op<11>(in1, acc, f); return;
		case 12: reduction_op<12>(in1, acc, f); return;
		case 13: reduction_op<13>(in1, acc, f); return;
		case 14: reduction_op<14>(in1, acc, f); return;
		case 15: reduction_op<15>(in1, acc, f); return;
		case 16: reduction_op<16>(in1, acc, f); return;
		case 17: reduction_op<17>(in1, acc, f); return;
		case 18: reduction_op<18>(in1, acc, f); return;
		case 19: reduction_op<19>(in1, acc, f); return;
		case 20: reduction_op<20>(in1, acc, f); return;
		case 21: reduction_op<21>(in1, acc, f); return;
		case 22: reduction_op<22>(in1, acc, f); return;
		case 23: reduction_op<23>(in1, acc, f); return;
		case 24: reduction_op<24>(in1, acc, f); return;
		case 25: reduction_op<25>(in1, acc, f); return;
		case 26: reduction_op<26>(in1, acc, f); return;
		case 27: reduction_op<27>(in1, acc, f); return;
		case 28: reduction_op<28>(in1, acc, f); return;
		case 29: reduction_op<29>(in1, acc, f); return;
		case 30: reduction_op<30>(in1, acc, f); return;
		case 31: reduction_op<31>(in1, acc, f); return;
		default:
			reduction_op<32>(in1, acc, f);
			N -= 32;
			in1 += 32;
		}
	} while (N > 0);
}

inline float unorm(const float* in, int N) {
	float r = 0.0f;
	uvred(in, r, N, [](const auto& in1, float& acc) {
		acc += in1.squaredNorm();
		});
	return sqrtf(r);
}

inline float udot(const float* in1, const float* in2, int N) {
	float r = 0.0f;
	uvop(nullptr, in1, in2, r, N, [](auto& out, const auto& in1, const auto& in2, float& acc) {
		acc += in1.dot(in2);
		});
	return r;
}

template <typename MatrixType1, typename MatrixType2, typename MatrixType3>
void colmul(MatrixType3& out, const MatrixType1& leftMat, const MatrixType2& rightMat) {
	constexpr int rows1 = MatrixType1::RowsAtCompileTime;
	constexpr int N = MatrixType1::ColsAtCompileTime;
	constexpr int cols2 = MatrixType2::ColsAtCompileTime;
	using Scalar = typename MatrixType1::Scalar;
	const Eigen::Matrix<Scalar, N, rows1> leftMatCW = leftMat.transpose();
	for (int j = 0; j < cols2; j++) {
		for (int i = 0; i < rows1; i++) {
			out(i, j) = udot(&leftMatCW(0,i),&rightMat(0,j),N);
		}
	}
}

template <typename MatrixType1, typename MatrixType2, typename MatrixType3>
void colmulfst(MatrixType3& out, const MatrixType1& leftMat, const MatrixType2& rightMat) {
	constexpr int rows1 = MatrixType1::RowsAtCompileTime;
	constexpr int N = MatrixType1::ColsAtCompileTime;
	constexpr int cols2 = MatrixType2::ColsAtCompileTime;
	using Scalar = typename MatrixType1::Scalar;
	for (int j = 0; j < cols2; j++) {
		for (int i = 0; i < rows1; i++) {
			out(i, j) = udot(&leftMat(0, i), &rightMat(0, j), N);
		}
	}
}


template <typename MatrixTypeX, typename MatrixTypeA, typename MatrixTypeY>
//__host__ __device__
void QRSolve(
	MatrixTypeX& X,
	MatrixTypeA& A,
	MatrixTypeY& Y)
{
	constexpr int cols = MatrixTypeA::ColsAtCompileTime;
	constexpr int rows = MatrixTypeA::RowsAtCompileTime;
	constexpr int ycols = MatrixTypeY::ColsAtCompileTime;
	for (int i = 0; i < cols; ++i) {
		int N = rows - i;
		float r = unorm(&A(i, i), N);
		if (r == 0)continue;
		float x1 = A(i, i);
		float t = 1.0f / (r * (r + fabsf(A(i, i))));
		if (x1 >= 0.0f) {
			A(i, i) += r;
		}
		else {
			A(i, i) -= r;
		}
		for (int j = 0; j < ycols; j++) {
			float g = udot(&A(i, i), &Y(i, j), N) * t;
			uvop(&Y(i, j), &Y(i, j), &A(i, i), g, N, [](auto& out, const auto& in1, const auto& in2, float& acc) {
				out = in1 - in2 * acc;
				});
		}
		for (int j = i + 1; j < cols; j++) {
			float g = udot(&A(i, i), &A(i, j), N) * t;
			uvop(&A(i, j), &A(i, j), &A(i, i), g, N, [](auto& out, const auto& in1, const auto& in2, float& acc) {
				out = in1 - in2 * acc;
				});
		}
		if (x1 >= 0.0f) {
			A(i, i) = -r;
		}
		else {
			A(i, i) = r;
		}
	}
	for (int i = 0; i < cols; i++) {
		for (int j = i; j < cols; j++) {
			A(j, i) = A(i, j);
		}
	}
	for (int j = 0; j < ycols; ++j) {
		int i = cols - 1;
		X(i, j) = Y(i, j) / A(i, i);
		for (int i = cols - 2; i >= 0; --i) {
			X(i, j) = (Y(i, j) - udot(&A(i + 1, i), &X(i + 1, j), cols - i - 1)) / A(i, i);
		}
	}
}

template <typename MatrixType>
//__host__ __device__
void expm(
	MatrixType& Y,
	MatrixType& X
	)
{
	float l1norm = inf;
	constexpr int cols = MatrixType::ColsAtCompileTime;
	constexpr int rows = MatrixType::RowsAtCompileTime;
	using Scalar = typename MatrixType::Scalar;
	for (int i = 0; i < cols;i++) {
		//uvred(&X(0, i), l1norm, rows, [](const auto& in1, float& acc) {
		//	acc = in1;
		//	});
	}
	const Scalar l1norm = X.cwiseAbs().colwise().sum().maxCoeff();
	MatrixType S,N,D,T;
	N.setIdentity();
	D.setIdentity();
	S = X;
	T = S * 0.500000000000007f;
	N += T;
	D -= T;
	colmul(S, S, X);
	T = S * 0.107142857142861f;
	N += T;
	D += T;
	colmul(S, S, X);
	T = S * 0.0119047619047626f;
	N += T;
	D -= T;
	colmul(S, S, X);
	T = S * 0.000595238095238149f;
	N += T;
	D -= T;
	QRSolve(Y,D,N);
}


int main(int argc, char* argv[])
{
	IPCConnect();
	LARGE_INTEGER frequency;
	LARGE_INTEGER start, end;
	double elapsedTime1 = 0, elapsedTime2 = 0;
	QueryPerformanceFrequency(&frequency);
	QueryPerformanceCounter(&start);

	IPCResetFile(1, 1024);

	Eigen::Matrix<float, 3, 3> X, X2[10];
	X << 0.888888888888889, 0.111111111111111, 0.666666666666667,
		0.333333333333333, 0.555555555555556, 0.777777777777778,
		0.444444444444444, 1.000000000000000, 0.222222222222222;
	Eigen::Matrix<float, 3, 3> Y, Y2[10];
	Eigen::Matrix<float, 3, 3> Z, Z2[10];
	Y = X.array() + 1;

	Z = X * Y;
	eigenWrite(Z, "Z1");
	colmul(Z, X, Y);
	eigenWrite(Z, "Z2");

	for (int j = 0; j < 1000; j++) {
		for (int i = 0; i < 10; i++) {
			X2[i] = X;
		}
		QueryPerformanceCounter(&start);

		colmul(Z2[0], X2[0], Y2[0]);
		colmul(Z2[1], X2[1], Y2[1]);
		colmul(Z2[2], X2[2], Y2[2]);
		colmul(Z2[3], X2[3], Y2[3]);
		colmul(Z2[4], X2[4], Y2[4]);
		colmul(Z2[5], X2[5], Y2[5]);
		colmul(Z2[6], X2[6], Y2[6]);
		colmul(Z2[7], X2[7], Y2[7]);
		colmul(Z2[8], X2[8], Y2[8]);
		colmul(Z2[9], X2[9], Y2[9]);

		QueryPerformanceCounter(&end);
		elapsedTime1 += 1000.0 * (end.QuadPart - start.QuadPart) / frequency.QuadPart;
	}

	for (int j = 0; j < 1000; j++) {
		for (int i = 0; i < 10; i++) {
			X2[i] = X;
		}
		QueryPerformanceCounter(&start);

		Z2[0] = X2[0] * Y2[0];
		Z2[1] = X2[1] * Y2[1];
		Z2[2] = X2[2] * Y2[2];
		Z2[3] = X2[3] * Y2[3];
		Z2[4] = X2[4] * Y2[4];
		Z2[5] = X2[5] * Y2[5];
		Z2[6] = X2[6] * Y2[6];
		Z2[7] = X2[7] * Y2[7];
		Z2[8] = X2[8] * Y2[8];
		Z2[9] = X2[9] * Y2[9];

		QueryPerformanceCounter(&end);
		elapsedTime2 += 1000.0 * (end.QuadPart - start.QuadPart) / frequency.QuadPart;
	}

	std::cout << "Elapsed CPU time1: " << elapsedTime1 << " ms\n";
	std::cout << "Elapsed CPU time2: " << elapsedTime2 << " ms\n";



	//std::cout << "X2=" << X2[0] << std::endl;
	//std::cout << "Y2=" << Y2[0] << std::endl;
	//std::cout << "Y=" << Y << std::endl;



	//IPCResetFile(1, 1024);
	//eigenWrite(A, "A");
	//eigenWrite(B, "B");

	//main_kernel();



	getchar();
	IPCClose();
	return 0;
}
