import cupy as cp
from cupyx.scipy.ndimage import correlate


def get_filter_cupy(w1, w2, w3, w_out):
    """
    CuPy implementation of the upstream PyTorch traversability filter.

    Uses the original learned weights and convolution dilations.
    """

    kernels = []

    for dilation, weights in [(1, w1), (2, w2), (3, w3)]:
        weights = cp.asarray(weights, dtype=cp.float32)

        if weights.shape != (4, 1, 3, 3):
            raise ValueError(f"Unexpected weight shape: {weights.shape}")

        for channel in range(4):
            size = 2 * dilation + 1

            kernel = cp.zeros((size, size), dtype=cp.float32)
            kernel[::dilation, ::dilation] = weights[channel, 0]

            kernels.append(kernel)

    output_weights = cp.asarray(
        w_out, dtype=cp.float32
    ).reshape(12)

    def traversability_filter(elevation):
        elevation = cp.asarray(elevation, dtype=cp.float32)

        if elevation.ndim != 2 or min(elevation.shape) < 7:
            raise ValueError("Expected a 2D elevation grid of at least 7x7")

        height, width = elevation.shape

        score = cp.zeros(
            (height - 6, width - 6),
            dtype=cp.float32
        )

        for index, kernel in enumerate(kernels):
            response = correlate(
                elevation,
                kernel,
                mode="constant",
                cval=0.0
            )

            response = response[3:-3, 3:-3]

            score += cp.abs(response) * output_weights[index]

        return cp.exp(-score)[None, None, :, :]

    return traversability_filter
