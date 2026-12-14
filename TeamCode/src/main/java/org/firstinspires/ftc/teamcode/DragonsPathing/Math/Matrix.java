package org.firstinspires.ftc.teamcode.DragonsPathing.Math;

public final class Matrix {

    private Matrix() {}

    public static double[][] copy(double[][] matrix) {

        double[][] result = new double[matrix.length][matrix[0].length];

        for (int i = 0; i < matrix.length; i++) {
            System.arraycopy(matrix[i], 0, result[i], 0, matrix[i].length);
        }
        return result;
    }

    public static double[][] add(double[][] A, double[][] B) {

        double[][] result = new double[A.length][A[0].length];

        for (int i = 0; i < A.length; i++) {

            for (int j = 0; j < A[0].length; j++) {

                result[i][j] = A[i][j] + B[i][j];
            }
        }
        return result;
    }

    public static double[][] subtract(double[][] A, double[][] B) {

        double[][] result = new double[A.length][A[0].length];

        for (int i = 0; i < A.length; i++) {

            for (int j = 0; j < A[0].length; j++) {

                result[i][j] = A[i][j] - B[i][j];
            }
        }
        return result;
    }

    public static double[][] multiply(double[][] A, double[][] B) {

        if (A[0].length != B.length) {
            throw new IllegalArgumentException("Invalid matrix dimensions.");
        }

        double[][] result = new double[A.length][B[0].length];

        for (int row = 0; row < A.length; row++) {

            for (int col = 0; col < B[0].length; col++) {

                double value = 0;

                for (int k = 0; k < A[0].length; k++) {

                    value += A[row][k] * B[k][col];
                }

                result[row][col] = value;
            }
        }
        return result;
    }

    public static double[][] transpose(double[][] A) {

        double[][] result = new double[A[0].length][A.length];

        for (int row = 0; row < A.length; row++) {

            for (int col = 0; col < A[0].length; col++) {

                result[col][row] = A[row][col];
            }
        }

        return result;
    }

    public static double maxDifference(double[][] A, double[][] B) {

        double maximum = 0;

        for (int row = 0; row < A.length; row++) {

            for (int col = 0; col < A[0].length; col++) {

                double difference = Math.abs(A[row][col] - B[row][col]);

                maximum = Math.max(maximum, difference);
            }
        }

        return maximum;
    }

    public static double[][] inverse(double[][] A) {

        int n = A.length;

        if (A[0].length != n) {
            throw new IllegalArgumentException("Matrix must be square.");
        }

        double[][] augmented = new double[n][2 * n];

        for (int row = 0; row < n; row++) {
            for (int col = 0; col < n; col++) {
                augmented[row][col] = A[row][col];
            }

            augmented[row][row + n] = 1;
        }

        for (int pivot = 0; pivot < n; pivot++) {

            int bestRow = pivot;

            for (int row = pivot + 1; row < n; row++) {
                if (Math.abs(augmented[row][pivot]) > Math.abs(augmented[bestRow][pivot])) {
                    bestRow = row;
                }
            }

            double[] temp = augmented[pivot];

            augmented[pivot] = augmented[bestRow];

            augmented[bestRow] = temp;

            double pivotValue = augmented[pivot][pivot];

            if (Math.abs(pivotValue) < 1e-12) {

                throw new IllegalArgumentException("Matrix is singular.");
            }

            for (int col = 0; col < 2 * n; col++) {

                augmented[pivot][col] /= pivotValue;
            }

            for (int row = 0; row < n; row++) {

                if (row == pivot) {
                    continue;
                }

                double factor = augmented[row][pivot];

                for (int col = 0; col < 2 * n; col++) {

                    augmented[row][col] -= factor * augmented[pivot][col];
                }
            }
        }

        double[][] inverse = new double[n][n];

        for (int row = 0; row < n; row++) {

            for (int col = 0; col < n; col++) {

                inverse[row][col] = augmented[row][col + n];
            }
        }

        return inverse;
    }

    public static double[][] identity(int size) {

        double[][] result = new double[size][size];

        for (int i = 0; i < size; i++) {
            result[i][i] = 1.0;
        }

        return result;
    }
}
