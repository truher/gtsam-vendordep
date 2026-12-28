package gtsam;

public interface BetweenFactor<T, V extends VectorType<V>> {

    V evaluateError(T R1, T R2);

    V evaluateError(T R1, T R2, Matrix H1, Matrix H2);
}
