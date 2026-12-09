#pragma once
#define CUDA_ON

#ifdef CUDA_ON

#define CUDA_FUN __device__ __host__ inline

int main_kernel(void);


#else

#define CUDA_FUN inline

int main_kernel(void);

#endif
