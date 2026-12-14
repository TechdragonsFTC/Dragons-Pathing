
package org.firstinspires.ftc.teamcode.DragonsPathing.Controllers;

import org.firstinspires.ftc.teamcode.DragonsPathing.Math.Matrix;

public class LQR {
    private double[][] A;
    private double[][] B;
    private double[][] Q;
    private double[][] R;
    private double[][] P;
    private double[][] K;
    private int maxIterations = 100000;
    private double riccatiTolerance = 1e-1;
    private final double[] error;
    private final double[] output;

    public LQR(double[][] A, double[][] B, double[][] Q, double[][] R) {

        setSystem(A, B);
        setCost(Q, R);

        error = new double[A.length];
        output = new double[B[0].length];

        calculateController();
    }

    public double[] calculate(double[] referenceState, double[] currentState) {

        validateState(referenceState, currentState);

        int stateCount = A.length;
        int controlCount = B[0].length;

        for (int i = 0; i < stateCount; i++) {
            error[i] = currentState[i] - referenceState[i];
        }

        for (int row = 0; row < controlCount; row++) {

            double value = 0;

            for (int col = 0; col < stateCount; col++) {
                value += K[row][col] * error[col];
            }

            output[row] = -value;
        }

        return output;
    }

    public void setSystem(double[][] A, double[][] B) {
        validateSystem(A, B);

        this.A = Matrix.copy(A);
        this.B = Matrix.copy(B);
    }

    public void setCost(double[][] Q, double[][] R) {
        validateCost(Q, R);

        this.Q = Matrix.copy(Q);
        this.R = Matrix.copy(R);
    }

    public void calculateController() {
        P = solveRiccati();
        K = calculateGain();
    }


    private double[][] solveRiccati() {
        double[][] P = Matrix.copy(Q);
        double[][] AT = Matrix.transpose(A);
        double[][] BT = Matrix.transpose(B);

        for (int iteration = 0; iteration < maxIterations; iteration++) {

            double[][] BTP = Matrix.multiply(BT, P);

            double[][] BTPB = Matrix.multiply(BTP, B);

            double[][] middle = Matrix.add(R, BTPB);

            double[][] middleInverse = Matrix.inverse(middle);

            double[][] ATP = Matrix.multiply(AT, P);

            double[][] ATPA = Matrix.multiply(ATP, A);

            double[][] ATPB = Matrix.multiply(ATP, B);

            double[][] BTPA = Matrix.multiply(BTP, A);

            double[][] correction = Matrix.multiply(ATPB, Matrix.multiply(middleInverse, BTPA));

            double[][] PNew = Matrix.add(Matrix.subtract(ATPA, correction), Q);

            if (Matrix.maxDifference(P, PNew) < riccatiTolerance) {
                return PNew;
            }

            P = PNew;
        }

        throw new IllegalStateException("A equação de Riccati não convergiu.");
    }


    private double[][] calculateGain() {

        double[][] BT = Matrix.transpose(B);

        double[][] BTP = Matrix.multiply(BT, P);

        double[][] BTPB = Matrix.multiply(BTP, B);

        double[][] middle = Matrix.add(R, BTPB);

        double[][] middleInverse = Matrix.inverse(middle);

        double[][] BTPA = Matrix.multiply(BTP, A);

        return Matrix.multiply(middleInverse, BTPA);
    }

    private void validateSystem(double[][] A, double[][] B) {

        if (A.length != A[0].length) {
            throw new IllegalArgumentException("A deve ser quadrada.");
        }
        if (B.length != A.length) {
            throw new IllegalArgumentException("B deve possuir o mesmo número de linhas que A.");
        }
    }

    private void validateCost(double[][] Q, double[][] R) {

        if (A == null || B == null) {
            throw new IllegalStateException("Defina A e B primeiro.");
        }

        int states = A.length;
        int controls = B[0].length;

        if (Q.length != states || Q[0].length != states) {
            throw new IllegalArgumentException("Q deve possuir dimensão " + states + "x" + states);
        }

        if (R.length != controls || R[0].length != controls) {
            throw new IllegalArgumentException("R deve possuir dimensão " + controls + "x" + controls);
        }
    }

    private void validateState(double[] referenceState, double[] currentState) {

        if (referenceState.length != currentState.length) {
            throw new IllegalArgumentException("Reference e Current devem possuir o mesmo tamanho.");
        }

        if (currentState.length != A.length) {
            throw new IllegalArgumentException("O estado deve possuir " + A.length + " elementos.");
        }
    }

    public void setRiccatiTolerance(double tolerance) {
        this.riccatiTolerance = Math.abs(tolerance);
    }

    public void setMaxIterations(int maxIterations) {
        if (maxIterations <= 0) {
            throw new IllegalArgumentException("maxIterations deve ser maior que zero.");
        }
        this.maxIterations = maxIterations;
    }

    public double[][] getK() {
        return Matrix.copy(K);
    }

    public double[][] getP() {
        return Matrix.copy(P);
    }

    public double[] getError() {
        return error.clone();
    }

    public double[] getOutput() {
        return output.clone();
    }
}