// IPC_CPP_MATLAB.cpp : This file contains the 'main' function. Program execution begins and ends there.
//

#include <iostream>
#include <fstream>
#include <vector>
#include <chrono>
#include <thread>
#include <cstring>
#include <windows.h>
#include <cstdio>
#include <stdint.h>
#include <stdio.h>
#include <cmath>
#include <Eigen/Dense>

using namespace Eigen;


HANDLE hFileMem1 = NULL;
HANDLE hMapMem1 = NULL;
double* ipcMem1 = nullptr;

HANDLE hFileMem2 = NULL;
HANDLE hMapMem2 = NULL;
double* ipcMem2 = nullptr;

size_t ipcMemSize = 0;  // in bytes

bool IPCConnect(const std::string& filename, HANDLE& hFile, HANDLE& hMap, double*& memPtr) {
    char buffer[MAX_PATH];
    DWORD len = GetTempPathA(MAX_PATH, buffer);
    std::string tempPath(buffer, len);
    std::string fullPath = tempPath + filename;

    hFile = CreateFileA(
        fullPath.c_str(),
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        OPEN_EXISTING,
        FILE_ATTRIBUTE_NORMAL,
        NULL
    );
    if (hFile == INVALID_HANDLE_VALUE) {
        std::cerr << "CreateFileA failed for " << filename << ": " << GetLastError() << std::endl;
        return false;
    }

    LARGE_INTEGER fileSize;
    if (!GetFileSizeEx(hFile, &fileSize)) {
        std::cerr << "GetFileSizeEx failed for " << filename << ": " << GetLastError() << std::endl;
        CloseHandle(hFile);
        return false;
    }
    ipcMemSize = static_cast<size_t>(fileSize.QuadPart);
    std::cout << "File size of " << filename << ": " << ipcMemSize << " bytes\n";

    hMap = CreateFileMappingA(
        hFile,
        NULL,
        PAGE_READWRITE,
        0,
        static_cast<DWORD>(fileSize.QuadPart),
        NULL  // anonymous map name
    );
    if (!hMap) {
        std::cerr << "CreateFileMapping failed for " << filename << ": " << GetLastError() << std::endl;
        CloseHandle(hFile);
        return false;
    }

    memPtr = static_cast<double*>(MapViewOfFile(
        hMap,
        FILE_MAP_ALL_ACCESS,
        0, 0,
        ipcMemSize
    ));

    if (!memPtr) {
        std::cerr << "MapViewOfFile failed for " << filename << ": " << GetLastError() << std::endl;
        CloseHandle(hMap);
        CloseHandle(hFile);
        return false;
    }

    return true;
}

bool IPCConnectMem1() {
    return IPCConnect("mem1.dat", hFileMem1, hMapMem1, ipcMem1);
}

bool IPCConnectMem2() {
    return IPCConnect("mem2.dat", hFileMem2, hMapMem2, ipcMem2);
}

void IPCCloseMem1() {
    if (ipcMem1) UnmapViewOfFile(ipcMem1);
    if (hMapMem1) CloseHandle(hMapMem1);
    if (hFileMem1) CloseHandle(hFileMem1);
    ipcMem1 = nullptr;
}

void IPCCloseMem2() {
    if (ipcMem2) UnmapViewOfFile(ipcMem2);
    if (hMapMem2) CloseHandle(hMapMem2);
    if (hFileMem2) CloseHandle(hFileMem2);
    ipcMem2 = nullptr;
}

void IPCWrite(const VectorXd& numberVec, const VectorXd& dataVec, const VectorXd& timeVec, double* mem) {
    const size_t header = 3;
    size_t bufferSize = static_cast<size_t>(mem[0]);
    size_t N = std::min<size_t>(dataVec.size(), bufferSize);
    size_t writePtr = static_cast<size_t>(mem[2]);

    MatrixXd X(3, N);  // Each column is [number; data; time]
    X.row(0) = numberVec.head(N).transpose();
    X.row(1) = dataVec.head(N).transpose();
    X.row(2) = timeVec.head(N).transpose();

    VectorXd Y = Eigen::Map<VectorXd>(X.data(), 3 * N);  // Flatten column-wise

    size_t M = std::min<size_t>(bufferSize - writePtr, N);
    size_t Q = N - M;

    // First part: direct write
    std::memcpy(&mem[header + writePtr * 3], Y.data(), sizeof(double) * M * 3);

    // Wrap-around part
    if (Q > 0) {
        std::memcpy(&mem[header], Y.data() + M * 3, sizeof(double) * Q * 3);
    }

    // Update write pointer
    writePtr = (writePtr + N) % bufferSize;
    mem[2] = static_cast<double>(writePtr);
}

bool IPCRead(double* mem, VectorXd& number, VectorXd& data, VectorXd& time) {
    const size_t header = 3;
    size_t bufferSize = static_cast<size_t>(mem[0]);
    size_t readPtr = static_cast<size_t>(mem[1]);
    size_t writePtr = static_cast<size_t>(mem[2]);

    ptrdiff_t N = static_cast<ptrdiff_t>(writePtr) - static_cast<ptrdiff_t>(readPtr);
    if (N == 0) return false;
    if (N < 0) N += bufferSize;

    size_t totalSamples = static_cast<size_t>(N);
    VectorXd Y(totalSamples * 3);

    size_t M = std::min<size_t>(bufferSize - readPtr, totalSamples);
    size_t Q = totalSamples - M;

    std::memcpy(Y.data(), &mem[header + readPtr * 3], sizeof(double) * M * 3);
    if (Q > 0) {
        std::memcpy(Y.data() + M * 3, &mem[header], sizeof(double) * Q * 3);
    }

    // Reshape into 3 x N matrix
    Map<Matrix<double, 3, Dynamic>> X(Y.data(), 3, totalSamples);
    number = X.row(0).transpose();
    data = X.row(1).transpose();
    time = X.row(2).transpose();

    // Update read pointer
    mem[1] = static_cast<double>(writePtr);
    return true;
}

int main()
{
    if (!IPCConnectMem1()) return 1; // for reading
    if (!IPCConnectMem2()) return 1; // for writing

    // Access mem1 via ipcMem1
    // Access mem2 via ipcMem2

    // Example: print first 3 header values
    std::cout << "mem1: bufferSize = " << ipcMem1[0]
        << ", readPointer = " << ipcMem1[1]
        << ", writePointer = " << ipcMem1[2] << std::endl;

    std::cout << "mem2: bufferSize = " << ipcMem2[0]
        << ", readPointer = " << ipcMem2[1]
        << ", writePointer = " << ipcMem2[2] << std::endl;

    double Fs = 1000.0;
    double Ts = 1 / Fs;

    VectorXd num, x, t;

    IPCRead(ipcMem1, num, x, t);
    IPCWrite(num, x, t, ipcMem2);


    // Your IPCRead/ipcWrite logic goes here...

    getchar();

    // Cleanup
    IPCCloseMem1();
    IPCCloseMem2();
    return 0;
}
