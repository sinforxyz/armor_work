#pragma once
#include <vector>
#include <cmath>

class Matrix {
private:
    std::vector<std::vector<double>> data;
    int rows, cols;
    
public:
    Matrix(int r = 0, int c = 0) : rows(r), cols(c) {
        data.resize(rows, std::vector<double>(cols, 0.0));
    }
    
    Matrix(int r, int c, double init_val) : rows(r), cols(c) {
        data.resize(rows, std::vector<double>(cols, init_val));
    }
    
    int getRows() const { return rows; }
    int getCols() const { return cols; }
    
    double& operator()(int i, int j) { return data[i][j]; }
    const double& operator()(int i, int j) const { return data[i][j]; }
    
    void setIdentity() {
        for (int i = 0; i < rows; i++)
            for (int j = 0; j < cols; j++)
                data[i][j] = (i == j) ? 1.0 : 0.0;
    }
    
    Matrix operator*(const Matrix& other) const {
        Matrix result(rows, other.cols);
        for (int i = 0; i < rows; i++)
            for (int j = 0; j < other.cols; j++)
                for (int k = 0; k < cols; k++)
                    result(i, j) += data[i][k] * other(k, j);
        return result;
    }
    
    Matrix operator+(const Matrix& other) const {
        Matrix result(rows, cols);
        for (int i = 0; i < rows; i++)
            for (int j = 0; j < cols; j++)
                result(i, j) = data[i][j] + other(i, j);
        return result;
    }
    
    Matrix operator-(const Matrix& other) const {
        Matrix result(rows, cols);
        for (int i = 0; i < rows; i++)
            for (int j = 0; j < cols; j++)
                result(i, j) = data[i][j] - other(i, j);
        return result;
    }
    
    Matrix transpose() const {
        Matrix result(cols, rows);
        for (int i = 0; i < rows; i++)
            for (int j = 0; j < cols; j++)
                result(j, i) = data[i][j];
        return result;
    }
    
    Matrix inverse3x3() const {
        Matrix inv(3, 3);
        double a11 = data[0][0], a12 = data[0][1], a13 = data[0][2];
        double a21 = data[1][0], a22 = data[1][1], a23 = data[1][2];
        double a31 = data[2][0], a32 = data[2][1], a33 = data[2][2];
        
        double det = a11 * (a22 * a33 - a23 * a32) -
                     a12 * (a21 * a33 - a23 * a31) +
                     a13 * (a21 * a32 - a22 * a31);
        
        if (fabs(det) < 1e-10) {
            inv.setIdentity();
            return inv;
        }
        
        inv(0, 0) = (a22 * a33 - a23 * a32) / det;
        inv(0, 1) = (a13 * a32 - a12 * a33) / det;
        inv(0, 2) = (a12 * a23 - a13 * a22) / det;
        inv(1, 0) = (a23 * a31 - a21 * a33) / det;
        inv(1, 1) = (a11 * a33 - a13 * a31) / det;
        inv(1, 2) = (a13 * a21 - a11 * a23) / det;
        inv(2, 0) = (a21 * a32 - a22 * a31) / det;
        inv(2, 1) = (a12 * a31 - a11 * a32) / det;
        inv(2, 2) = (a11 * a22 - a12 * a21) / det;
        
        return inv;
    }
};