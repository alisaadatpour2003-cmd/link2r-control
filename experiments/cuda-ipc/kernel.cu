#include "kernel.cuh"
#include "ipc.h"

#include "cuda_runtime.h"
#include "device_launch_parameters.h"
#include <stdio.h>
#include <curand_kernel.h>

#ifdef __CUDACC__
#include <thrust/complex.h>
#define EIGEN_NO_DEBUG
#define EIGEN_DONT_PARALLELIZE
#define EIGEN_DONT_VECTORIZE
#define EIGEN_HAS_THRUST_COMPLEX
#define EIGEN_DEFAULT_DENSE_INDEX_TYPE int
#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable: 4068)
#endif
#include <Eigen\Core>
#include <Eigen\Dense>
#ifdef _MSC_VER
#pragma warning(pop)
#endif
#else
#define EIGEN_NO_DEBUG
#define EIGEN_HAS_OPENMP 1
#define EIGEN_DEFAULT_DENSE_INDEX_TYPE int
#include <Eigen\Core>
#include <Eigen\Dense>
#endif

__device__ inline int serialId() {
	int blockVolume = blockDim.x * blockDim.y * blockDim.z;
	int gridStrideY = gridDim.x;
	int gridStrideZ = gridDim.x * gridDim.y;
	int threadOffsetInBlock =
		threadIdx.x +
		threadIdx.y * blockDim.x +
		threadIdx.z * blockDim.x * blockDim.y;
	int blockIndexLinear =
		blockIdx.x +
		blockIdx.y * gridStrideY +
		blockIdx.z * gridStrideZ;
	return threadOffsetInBlock + blockIndexLinear * blockVolume;
}

__device__ __host__ inline uint32_t splitmix32(uint32_t& state) {
	uint32_t z = (state += 0x9E3779B9u);
	z = (z ^ (z >> 16)) * 0x85ebca6bu;
	z = (z ^ (z >> 13)) * 0xc2b2ae35u;
	return z ^ (z >> 16);
}

__device__ __host__ inline float randu(uint32_t& x) {
	return ((float)splitmix32(x)) * (1.0f / 4294967296.0f);
}

__device__ __host__ inline float boxmuller(const float& u1, const float& u2) {
	return sqrtf(-2.0f * logf(u1)) * cosf(u2 * 6.283185307179586476925286766559f);
}

__device__ __host__ inline float randn(uint32_t& x) {
	return boxmuller(randu(x), randu(x));
}



constexpr float NI = 0.1f;
constexpr float NV = 0.5f;
constexpr float Voltage_Derating = 0.95;
constexpr float pi = 3.1415926535897932384626433832795f;
constexpr float pi2 = 6.283185307179586476925286766559f;
constexpr float inf = 100000000000000000000000.0f;
constexpr uint32_t seed = 16777216;

//constexpr float Rmax = 100.0f;
//constexpr float Rmin = 0.01f;
constexpr float VoRmax = 0.5f;
constexpr float VoRmin = 0.01f;
constexpr float LoRmax = 0.1f;
constexpr float LoRmin = 10.0e-6f;
constexpr float VMmax = 6.0f;
constexpr float VMmin = 24.0f;
constexpr float IMmax = 30.0f;
constexpr float IMmin = 1.0f;
constexpr float Pmax = 0.5f;
constexpr float Pmin = 0.0005f;
//constexpr float Fmax = 2000.0f;
//constexpr float Fmin = 10.0f;




struct Parameter {
	float R;
	float L;
	float P;
	float W;
	float Wm;
	float Vm;
	float Im;
	float Ir;
	float Tsim;
};

struct Variable {
	float Kp;
	float Ki;
};

__device__ inline float PMSM_FOC_WMAX_3(Parameter& param, int Display_Enable) {
	int threadId = serialId();
	float R = param.R;
	float L = param.L;
	float P = param.P;
	float W = param.W;
	float Wm = param.Wm;
	float Vm = param.Vm;
	float Im = param.Im;
	float Ir = param.Ir;
	float Tsim = param.Tsim;
	Vm = Vm * Voltage_Derating;
	if (Vm < R * Im) {
		if (Display_Enable) {
			strWrite("Voltage is too low!Vm < R * Im", "message1", threadId);
		}
	}
	float W_MAX = 2000.0f * pi2;
	float W_MPTV = (Vm * R) / (sqrtf(R * R * P * P - L * L * Vm * Vm));
	float Id_MTPV = -(W_MPTV * W_MPTV * L * P) / (R * R + L * L * W_MPTV * W_MPTV);
	if (Vm * L > R * P) {
		W_MPTV = inf;
		Id_MTPV = -P / L;
	}
	float Iq = 0.0f;
	float Id = -Im;
	float a = (L * L * (Id * Id + Iq * Iq) + P * P + 2.0f * L * Id * P);
	float b = (2.0f * R * P * Iq);
	float c = R * R * (Id * Id + Iq * Iq) - Vm * Vm;
	float delta = (b * b - 4.0f * a * c);
	float W_FW2 = (sqrtf(delta) - b) * 0.5f / a;
	if (fabsf(Id_MTPV) < Im) {
		W_MAX = W_MPTV;
		if (W_MAX == inf) {
			if (Display_Enable) {
				strWrite("Maximum MTPV Speed is Infinite!(Vm * L > R * P)", "message2", threadId);
			}
		}
	}
	else {
		W_MAX = W_FW2;
	}
	if (W_MAX > 2000.0f * pi2) {
		if (Display_Enable) {
			strWrite("Maximum Speed is too high!", "message3", threadId);
		}
		W_MAX = 2000.0f * pi2;
	}
	else {

	}
	if (Display_Enable) {
		scalarWrite(W_MAX, "W_max", threadId);
	}
	//IPCFlushDevice();
	Vm = Vm / Voltage_Derating;
	if (W_MAX == 0.0f) {
		W_MAX = 1;
	}
	return W_MAX;
}

//__device__ inline PMSM_FOC_FUN_3(Parameter& param, Variable& var, int Display_Enable) {
//	int threadId = serialId();
//	float R = param.R;
//	float L = param.L;
//	float P = param.P;
//	float W = param.W;
//	float Wm = param.Wm;
//	float Vm = param.Vm;
//	float Im = param.Im;
//	float Ir = param.Ir;
//	float Tsim = param.Tsim;
//
//	float Kp = var.Kp;
//	float Ki = var.Ki;
//
//	float COST = 0.0f;
//
//	if (Vm < R* Im){
//		if (Display_Enable) {
//			strWrite('Error: Vm<R*Im', "message1", threadId);
//		}
//		COST = inf;
//		return;
//	}
//	if (Ir > Im) {
//		if (Display_Enable) {
//			strWrite('Error: Ir>Im', "message2", threadId);
//		}
//		COST = inf;
//		return;
//	}
//	if ((R < 0.0f) || (L < 0.0f) || (P < 0.0f) || (W < 0.0f) || (Vm < 0.0f) || (Im < 0.0f) {
//		|| (Im < 0.0f) || (Ir < 0.0f) || (NI < 0.0f) || (Tsim < 0.0f))
//		if (Display_Enable) {
//			strWrite('Error: Some parameters are negative', "message3", threadId);
//		}
//		COST = inf;
//		return;
//	}
//	constexpr float Fs = 20e3;
//	constexpr float Ts = 1 / Fs;
//	float Lsim = floorf(Tsim / Ts);
//	constexpr float Lrnd = 8;
//	Eigne::Matrix<float,2,2> A;
//	A << -R/L, W ,
//		-W -R/L;
//	Eigne::Matrix<float, 2, 3> B;
//	B << 1.0f / L, 0.0f, 0.0f,
//		0.0f, 1.0f / L, -P / L;
//
//	Ad = expm(A * Ts);
//	Bd = A\(Ad - eye(2)) * B;
//	% [Ad, Bd] = c2d(A, B, Ts);
//	COST = 0;
//	t = (0:Lsim - 1)'*Ts;
//}
//
//
//
//% Fixed parameters
//Fs = 20e3;
//Ts = 1 / Fs;
//Lsim = floor(Tsim / Ts);
//Lrnd = 8;
//A = [-R / L, W; -W, -R / L];
//B = [1 / L, 0, 0; 0, 1 / L, -P / L];
//Ad = expm(A * Ts);
//Bd = A\(Ad - eye(2)) * B;
//% [Ad, Bd] = c2d(A, B, Ts);
//COST = 0;
//t = (0:Lsim - 1)'*Ts;
//% %Field Weakening Current Reference Generation
//if Display_Enable
//tet = (0:100 - 1)'/100*2*pi;
//Ix1 = zeros(size(tet));
//Iy1 = zeros(size(tet));
//Ix2 = zeros(size(tet));
//Iy2 = zeros(size(tet));
//for n = 1:100
//co = cos(tet(n));
//so = sin(tet(n));
//I1 = [co; so] * Im;
//V = [co; so] * Vm;
//E = [0; P* W];
//Z = [R - L * W; L* W R];
//Y = inv(Z);
//I2 = Y * V - Y * E;
//Ix1(n) = I1(1);
//Iy1(n) = I1(2);
//Ix2(n) = I2(1);
//Iy2(n) = I2(2);
//}
//plot(Ix1, Iy1, Ix2, Iy2)
//grid on
//}
//Vm = Vm * Voltage_Derating;
//Iq = Ir;
//a = (L ^ 2 * W ^ 2 + R ^ 2);
//b = 2 * L * P * W ^ 2;
//c = (R ^ 2 + L ^ 2 * W ^ 2) * Iq ^ 2 + 2 * Iq * P * R * W + P ^ 2 * W ^ 2 - Vm ^ 2;
//delta = b ^ 2 - 4 * a * c;
//Id = (+sqrt(delta) - b) / 2 / a;
//if delta > 0
//if Id > 0
//Id = 0;
//if Display_Enable
//disp("Speed Range: MTPA (nominal)");
//}
//else
//if norm([Id Iq]) < Im
//    if Display_Enable
//        disp("Speed Range: FW-1");
//}
//    else
//        k = (R ^ 2 + L ^ 2 * W ^ 2) * Im. ^ 2 + P ^ 2 * W ^ 2 - Vm ^ 2;
//a = (4 * L ^ 2 * P ^ 2 * W ^ 4 + 4 * R ^ 2 * P ^ 2 * W ^ 2);
//b = (4 * R * P * W * k);
//c = k ^ 2 - 4 * L ^ 2 * Im ^ 2 * P ^ 2 * W ^ 4;
//delta = b. ^ 2 - 4 * a * c;
//Iq = (+sqrt(delta) - b) / 2 / a;
//Id = -sqrt(Im. ^ 2 - Iq ^ 2);
//if delta > 0
//if Display_Enable
//disp("Speed Range: FW-2");
//}
//else
//if Display_Enable
//disp("Speed Range: Over-Speed");
//}
//}
//}
//}
//else
//Id = -(W ^ 2 * L * P) / (R. ^ 2 + L ^ 2 * W ^ 2);
//Iq = (Vm * sqrt(R ^ 2 + L ^ 2 * W ^ 2) - (R * P * W)) / (R ^ 2 + L ^ 2 * W ^ 2);
//if norm([Id Iq]) < Im
//    if Display_Enable
//        disp("Speed Range: MTPV");
//}
//    else
//        k = (R ^ 2 + L ^ 2 * W ^ 2) * Im. ^ 2 + P ^ 2 * W ^ 2 - Vm ^ 2;
//a = (4 * L ^ 2 * P ^ 2 * W ^ 4 + 4 * R ^ 2 * P ^ 2 * W ^ 2);
//b = (4 * R * P * W * k);
//c = k ^ 2 - 4 * L ^ 2 * Im ^ 2 * P ^ 2 * W ^ 4;
//delta = b. ^ 2 - 4 * a * c;
//Iq = (+sqrt(delta) - b) / 2 / a;
//Id = -sqrt(Im. ^ 2 - Iq ^ 2);
//if delta > 0
//if Display_Enable
//disp("Speed Range: FW-2");
//}
//else
//if Display_Enable
//disp("Speed Range: Over-Speed");
//}
//}
//}
//}
//Vm = Vm / Voltage_Derating;
//if norm([Id Iq]) > Im * 1.01
//if Display_Enable
//disp('Error: |I|>Im');
//}
//COST = inf;
//return;
//}
//Vd = R * Id - L * W * Iq;
//Vq = R * Iq + L * W * Id + P * W;
//if norm([Vd Vq]) > Vm * 1.01
//if Display_Enable
//disp('Error: |V|>Vm');
//}
//COST = inf;
//return;
//}
//if Display_Enable
//hold on
//plot(Id, Iq, '*')
//hold off
//}
//Idq_ref = [Id; Iq];
//%% Time Transient Simulation
//if Display_Enable
//Id_log = zeros(size(t));
//Iq_log = zeros(size(t));
//Vd_log = zeros(size(t));
//Vq_log = zeros(size(t));
//ITRd_LOG = zeros(size(t));
//ITRq_LOG = zeros(size(t));
//Ed_log = zeros(size(t));
//Eq_log = zeros(size(t));
//ITRR_LOG = zeros(size(t));
//ITRT_LOG = zeros(size(t));
//}
//if P* W > Vm
//Iq = 0;
//a = (L ^ 2 * W ^ 2 + R ^ 2);
//b = 2 * L * P * W ^ 2;
//c = P ^ 2 * W ^ 2 - Vm ^ 2;
//delta = b ^ 2 - 4 * a * c;
//Id = (+sqrt(delta) - b) / 2 / a;
//else
//Iq = 0;
//Id = 0;
//}
//Vd = R * Id - L * W * Iq;
//Vq = R * Iq + L * W * Id + P * W;
//for m = 1:Lrnd
//% Initialize state vectors
//Idq = [Id; Iq];
//Idq_z = [Id; Iq];
//Udq_z = [Vd; Vq];
//ITRdq = [Vd; Vq];
//% Initial conditions
//% teta_dist = 2 * pi * (m + 0) / Lrnd;
//Vdq = [Vd; Vq];
//LTRdq = [0; 0];
//LTRdq2 = [0; 0];
//VdqN = Vdq / norm(Vdq) * NV;
//if norm(Vdq) == 0
//VdqN = [NV; 0];
//}
//% ITRdq = ITRdq + [cos(teta_dist); sin(teta_dist)] * NV;
//ITRdq = ITRdq - VdqN;
//for n = 1:Lsim
//% Generate noise with the random stream
//Idq_m = Idq_z + randn(2, 1) * NI;
//Edq = Idq_ref - Idq_m;
//Edq_true = Idq_ref - Idq;
//% ITRr1 = norm(ITRdq);
//ITRdq = ITRdq + Edq * KI * Ts;
//ITRr2 = norm(ITRdq);
//ITRdq = ITRdq / ITRr2 * min(ITRr2, Vm * 1);
//if ITRr2 == 0
//ITRdq = [0; 0];
//}
//PTRdq = Edq * KP;
//Udq = ITRdq + PTRdq;
//Udqr = norm(Udq);
//% if Udqr > Vm
//% ITRdq = ITRdq / ITRr2 * min(ITRr2, Vm * 1);
//% if ITRr2 == 0
//% ITRdq = [0; 0];
//% }
//% else
//% ITRdq = ITRdq / ITRr2 * min(ITRr2, Vm * 1);
//% if ITRr2 == 0
//% ITRdq = [0; 0];
//% }
//% }
//Udq = Udq / Udqr * min(Udqr, Vm);
//if Udqr == 0
//Udq = [0; 0];
//}
//Idq_z = Idq;
//Idq = Ad * Idq + Bd * [Udq_z; W];
//Udq_z = Udq;
//K_cost = 1 / (Lrnd * Lsim);
//COST = COST + norm(Edq_true) * K_cost;
//if Display_Enable
//Id_log(n) = Idq(1);
//Iq_log(n) = Idq(2);
//Vd_log(n) = Udq(1);
//Vq_log(n) = Udq(2);
//ITRd_LOG(n) = ITRdq(1);
//ITRq_LOG(n) = ITRdq(2);
//Ed_log(n) = Edq_true(1);
//Eq_log(n) = Edq_true(2);
//ITRR_LOG(n) = norm([ITRdq(2), ITRdq(1)]);
//ITRT_LOG(n) = atan2(ITRdq(2), ITRdq(1));
//}
//}
//}
//if Display_Enable == 1
//plot(t, Vd_log, t, Vq_log, t, Id_log, t, Iq_log, t, ITRR_LOG, t, ITRT_LOG, t, Ed_log, t, Eq_log)
//legend('Vd', 'Vq', 'Id', 'Iq', 'ITRr', 'ITRt', 'Ed', 'Eq')
//drawnow
//}
//if Display_Enable
//fprintf('COST= %f\n', COST)
//}
//}





__global__ void kernel(void) {
	int threadId = serialId();
	uint32_t xstate = threadId + 1;
	Parameter param;

	float u = randu(xstate);
	scalarWrite(u, "randu", threadId);
	//IPCFlushDevice();
	param.Vm = VMmin + (VMmax - VMmin) * randu(xstate);
	param.Im = IMmin + (IMmax - IMmin) * randu(xstate);
	float Rmax = (param.Vm / param.Im) * VoRmax;
	float Rmin = Rmax * VoRmin;
	param.R = Rmin * powf((Rmax / Rmin), randu(xstate));
	param.L = LoRmin * powf((LoRmax / LoRmin), randu(xstate)) * param.R;
	param.P = Pmin * powf((Pmax / Pmin), randu(xstate));
	param.Tsim = fmaxf(10.0e-3f, param.L / param.R * 10.0f);
	param.Wm = PMSM_FOC_WMAX_3(param,1);
	IPCWrite(&param, "param", 9, 1, 1, 4, threadId);
	IPCFlushDevice();
}

__global__ void kernel_test(void) {
	int threadId = serialId();
	uint32_t xstate = threadId + 1;
	Parameter param;
	param.Vm = VMmin + (VMmax - VMmin) * randu(xstate);
	param.Im = IMmin + (IMmax - IMmin) * randu(xstate);
	float Rmax = (param.Vm / param.Im) * VoRmax;
	float Rmin = Rmax * VoRmin;
	param.R = Rmin * powf((Rmax / Rmin), randu(xstate));
	param.L = LoRmin * powf((LoRmax / LoRmin), randu(xstate)) * param.R;
	param.P = Pmin * powf((Pmax / Pmin), randu(xstate));
	param.Tsim = fmaxf(10.0e-3, param.L / param.R * 10.0f);
	param.Wm = PMSM_FOC_WMAX_3(param, 0);
}


int main_kernel(void)
{
	cudaError_t cudaStatus;
	cudaStatus = cudaSetDevice(0);
	if (cudaStatus != cudaSuccess) {
		fprintf(stderr, "cudaSetDevice failed!  Do you have a CUDA-capable GPU installed?");
		goto Error;
	}
	IPCConnectCuda();




	IPCResetFile(32*64, 1024);
	//kernel << < 32, 64 >> > ();
	//cudaDeviceSynchronize();


	cudaEvent_t start, stop;
	cudaEventCreate(&start);
	cudaEventCreate(&stop);
	cudaEventRecord(start);
	kernel_test << < 1024*64,512>> > ();
	cudaEventRecord(stop);
	cudaEventSynchronize(stop);
	float ms = 0;
	cudaEventElapsedTime(&ms, start, stop);
	printf("Elapsed GPU time: %f ms\n", ms);



Error:
	IPCCloseCuda();
	return 0;
}
