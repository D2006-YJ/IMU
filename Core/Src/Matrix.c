#include "Matrix.h"
#include <stddef.h>
#include <math.h>

static int matrix_lawful(size_t rows, size_t cols) {
    return rows > 0 &&
           cols > 0 &&
           rows <= MAX_ROW &&
           cols <= MAX_COL;
}

Matrix_t matrix_zero(size_t rows, size_t cols) {
    Matrix_t result = {0};

    if (!matrix_lawful(rows, cols)) {
        return result;
    }

    result.rows = rows;
    result.cols = cols;

    return result;
}

Matrix_t matrix_one(size_t size) {
    Matrix_t result = matrix_zero(size, size);
    size_t index;

    if (result.rows == 0U) {
        return result;
    }

    for (index = 0U; index < size; ++index) {
        result.data[index][index] = 1.0;
    }

    return result;
}

int matrix_add(const Matrix_t *left, const Matrix_t *right, Matrix_t *result)
{
    Matrix_t temp;
    size_t rows;
    size_t cols;

    if (left == NULL || right == NULL || result == NULL) {
        return -1;
    }

    if (left->rows != right->rows || left->cols != right->cols) {
        return -2;
    }

    temp = matrix_zero(left->rows, left->cols);

    if (temp.rows == 0) {
        return -3;
    }

    for (rows = 0; rows < left->rows; ++rows) {
        for (cols = 0; cols < left->cols; ++cols) {
            temp.data[rows][cols] = left->data[rows][cols] + right->data[rows][cols];
        }
    }

    *result = temp;

    return 0;
}

int matrix_down(const Matrix_t *left, const Matrix_t *right, Matrix_t *result) {
    Matrix_t temp;
    size_t rows;
    size_t cols;

    if (left == NULL || right == NULL || result == NULL) {
        return -1;
    }

    if (left->rows != right->rows || left->cols != right->cols) {
        return -2;
    }

    temp = matrix_zero(left->rows, left->cols);

    if (temp.rows == 0) {
        return -3;
    }

    for (rows = 0; rows < left->rows; ++rows) {
        for (cols = 0; cols < left->cols; ++cols) {
            temp.data[rows][cols] = left->data[rows][cols] - right->data[rows][cols];
        }
    }

    *result = temp;

    return 0;
}

int matrix_multiply(const Matrix_t *left, const Matrix_t *right, Matrix_t *result) {
    Matrix_t temp;
    size_t rows;
    size_t cols;
    size_t index;

    if (left == NULL || right == NULL || result == NULL) {
        return -1;
    }

    //判断左矩阵的列数等于右矩阵的行数
    if (left->cols != right->rows) {
        return -2;
    }

    temp = matrix_zero(left->rows, right->cols);

    if (temp.rows == 0) {
        return -3;
    }

    for (rows = 0; rows < left->rows; ++rows) {
        for (cols = 0; cols < right->cols; ++cols) {
            double sum = 0.0;

            for (index = 0; index < left->cols; ++index) {
                sum += left->data[rows][index] * right->data[index][cols];
            }

            temp.data[rows][cols] = sum;
        }
    }

    *result = temp;

    return 0;
}

int matrix_T(const Matrix_t *input,  Matrix_t *result) {
    Matrix_t temp;
    size_t rows;
    size_t cols;

    if (input == NULL || result == NULL) {
        return -1;
    }

    temp = matrix_zero(input->cols, input->rows);

    if (temp.rows == 0) {
        return -2;
    }

    for (rows = 0; rows < input->rows; ++rows) {
        for (cols = 0; cols < input->cols; ++cols) {
            temp.data[cols][rows] = input->data[rows][cols];
        }
    }

    *result = temp;

    return 0;
}

//交换增广矩阵两行,augmented由左侧原矩阵和右侧单位矩阵组成
static void exchange_rows(double augmented[MAX_ROW][MAX_COL * 2],size_t first_row,size_t second_row,size_t total_cols) {
    size_t cols;

    for (cols = 0; cols < total_cols; ++cols) {
        double temp = augmented[first_row][cols];

        augmented[first_row][cols] = augmented[second_row][cols];
        augmented[second_row][cols] = temp;
    }
}

int matrix_inverse(const Matrix_t *input, Matrix_t *result) {
    double augmented[MAX_ROW][MAX_COL * 2] = {{0,0}};
    const double singular_threshold = 1e-12;

    Matrix_t inverse;
    size_t size;
    size_t total_cols;
    size_t row;
    size_t col;
    size_t pivot_col;

    if (input == NULL || result == NULL) {
        return -1;
    }

    if (input->rows == 0 || input->rows != input->cols || input->rows > MAX_ROW) {
        return -2;
    }

    size = input->rows;
    total_cols = size * 2;
    inverse = matrix_zero(size, size);

    //构建增广矩阵
    for (row = 0; row < size; ++row) {
        for (col = 0; col < size; ++col) {
            augmented[row][col] = input->data[row][col];
        }

        augmented[row][size + row] = 1.0;
    }

    /*
    * 每次处理一个主元列，目标是将左半部分变成单位矩阵。
    */
    for (pivot_col = 0U; pivot_col < size; ++pivot_col) {
        size_t pivot_row = pivot_col;
        double largest_value =
            fabs(augmented[pivot_row][pivot_col]);

        /*
         * 部分主元选择：
         * 在当前列中寻找绝对值最大的元素作为主元，
         * 减小除以极小数造成的数值误差。
         */
        for (row = pivot_col + 1U; row < size; ++row) {
            double candidate =
                fabs(augmented[row][pivot_col]);

            if (candidate > largest_value) {
                largest_value = candidate;
                pivot_row = row;
            }
        }

        /* 主元太小，说明矩阵不可逆或数值上接近奇异。 */
        if (largest_value < singular_threshold) {
            return -3;
        }

        if (pivot_row != pivot_col) {
            exchange_rows(augmented,pivot_row,pivot_col,total_cols);
        }

        /*
         * 将主元所在行除以主元，
         * 使当前主元变为 1。
         */
        {
            double pivot =
                augmented[pivot_col][pivot_col];

            for (col = 0U; col < total_cols; ++col) {
                augmented[pivot_col][col] /= pivot;
            }
        }

        /*
         * 消去当前列中除主元之外的所有元素，
         * 使它们变为 0。
         */
        for (row = 0U; row < size; ++row) {
            double factor;

            if (row == pivot_col) {
                continue;
            }

            factor = augmented[row][pivot_col];

            for (col = 0U; col < total_cols; ++col) {
                augmented[row][col] -=
                    factor * augmented[pivot_col][col];
            }
        }
    }

    /*
     * 消元结束后：
     *
     * [ A | I ] -> [ I | A^-1 ]
     *
     * 取增广矩阵右半部分作为结果。
     */
    for (row = 0U; row < size; ++row) {
        for (col = 0U; col < size; ++col) {
            inverse.data[row][col] =
                augmented[row][size + col];
        }
    }

    *result = inverse;
    return 0;
}














