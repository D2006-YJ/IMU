#ifndef Matrix_H
#define Matrix_H

#include <stdio.h>

#define MAX_ROW 8
#define MAX_COL 8

typedef struct {
    size_t rows;
    size_t cols;
    double data[MAX_ROW][MAX_COL];
}Matrix_t;

Matrix_t matrix_zero(size_t rows, size_t cols);
Matrix_t matrix_one(size_t size);

int matrix_add(const Matrix_t *left, const Matrix_t *right, Matrix_t *result);
int matrix_down(const Matrix_t *left, const Matrix_t *right, Matrix_t *result);
int matrix_multiply(const Matrix_t *left, const Matrix_t *right, Matrix_t *result);
int matrix_T(const Matrix_t *input, Matrix_t *result);
int matrix_inverse(const Matrix_t *input, Matrix_t *result);


#endif