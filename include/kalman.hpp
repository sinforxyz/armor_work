#pragma once
#include "matrix.hpp"
#include <vector>
#include <cmath>
#include <string>

class KalmanFilter{
private:
Matrix X;
Matrix A;
Matrix B;
Matrix W;
Matrix U;
Matrix Z;
Matrix H;
Matrix P;
Matrix Q;
public:
// KalmanFilter():{}
};