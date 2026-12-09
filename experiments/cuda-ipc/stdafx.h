#pragma once
#include <windows.h>
#include <iostream>
#include <stdio.h>
#include <omp.h>
#include <cstdio>
#include <immintrin.h>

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

#include "kernel.cuh"
#include "ipc.h"
