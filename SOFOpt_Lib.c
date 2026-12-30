/**
 * [Kx_out, Ky_out, init_cost, optim_cost, result] = SOFOpt_mex(
 *     A, B, C, Q, R, X0, ConstraintGain, ConstraintGainValues, ..., Kx0)
 *
 * This function computes the output feedback gains for a given system.
 *
 * Inputs:
 *   A: State matrix (real double square matrix)
 *   B: Input matrix (real double matrix with rows matching A)
 *   C: Output matrix (real double matrix with columns matching A)
 *   Q: State weighting matrix (real double square matrix matching A dimensions)
 *   R: Input weighting matrix (real double matrix)
 *   X0: Initial state vector (real double vector)
 *   ConstraintGain: Logical mask selecting fixed entries of Ky
 *   ConstraintGainValues: Real matrix containing the fixed Ky values
 *   use_P_precond: optional logical scalar, default true
 *   rho_alpha: optional double scalar, default 1e-6
 *   Kx0: optional initial full-state gain, empty or size(B,2)-by-size(A,1)
 *   spectral_measure: optional, 0 for LogSumExp (default) or 1 for the energy trace
 *
 * Outputs:
 *   Kx_out: State feedback gain matrix of the output feedback solution
 *   Ky_out: Output feedback gain matrix
 *   init_cost: LQR full state feedback cost
 *   optim_cost: Output feedback cost
 *   result: Solver result string
 *
 * To display this help message, call the function with a single string argument:
 *   SOFOpt_mex('help')
 */
#include "mex.h"
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <SOFOpt_LibItf.h>

// Function help message
void printHelp() {
    mexPrintf("Usage: [Kx_out, Ky_out, init_cost, optim_cost, result] = SOFOpt_mex(A, B, C, Q, R, X0, ConstraintGain, ConstraintGainValues, use_P_precond, rho_alpha, beta, r, c, Kx0, spectral_measure)\n");
    mexPrintf("Inputs:\n");
    mexPrintf("  A: State matrix (real double square matrix)\n");
    mexPrintf("  B: Input matrix (real double matrix with rows matching A)\n");
    mexPrintf("  C: Output matrix (real double matrix with columns matching A)\n");
    mexPrintf("  Q: State weighting matrix (real double square matrix matching A dimensions)\n");
    mexPrintf("  R: Input weighting matrix (real double matrix)\n");
    mexPrintf("  X0: Initial state vector (real double vector)\n");
    mexPrintf("  ConstraintGain: Logical mask; true entries of Ky are fixed\n");
    mexPrintf("  ConstraintGainValues: Real matrix containing the fixed Ky values\n");
    mexPrintf("  use_P_precond: use P ARE matrix as preconditioner (logical scalar, optional)\n");
    mexPrintf("  rho_alpha: spectral abscissa safety ratio (double scalar, optional, default 1e-6)\n");
    mexPrintf("  beta: spectral abscissa smoothing softmax parameter (double scalar, optional, default 100, or 1e4 for the energy trace)\n");
    mexPrintf("  r: Performance index relative safety shift (double scalar, optional, default 1e-5)\n");
    mexPrintf("  c: Performance index smoothing ratio (double scalar, optional, default 500)\n");
    mexPrintf("  Kx0: optional initial full-state gain, empty or size(B,2)-by-size(A,1)\n");
    mexPrintf("  spectral_measure: 0 for LogSumExp (default), 1 for the energy trace\n");
    mexPrintf("Outputs:\n");
    mexPrintf("  Kx_out: State feedback gain matrix of the output feedback solution\n");
    mexPrintf("  Ky_out: Output feedback gain matrix\n");
    mexPrintf("  init_cost: LQR full state feedback cost\n");
    mexPrintf("  optim_cost: Output feedback cost\n");
    mexPrintf("  result: Solver result string\n");
}

void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[])
{
    if (nrhs == 0) {
        printHelp();
        return;
    }

    if (nrhs < 8 || nrhs > 15)
    {
        mexErrMsgIdAndTxt("MATLAB:SOFOpt:invalidNumInputs", "Eight to fifteen input arguments required.");
    }
    if (nlhs < 4 || nlhs > 5)
    {
        mexErrMsgIdAndTxt("MATLAB:OutputFeedback:invalidNumOutputs", "Four or five output arguments required.");
    }

    if (!mxIsDouble(prhs[0]) || mxIsComplex(prhs[0]) ||
        !mxIsDouble(prhs[1]) || mxIsComplex(prhs[1]) ||
        !mxIsDouble(prhs[2]) || mxIsComplex(prhs[2]) ||
        !mxIsDouble(prhs[3]) || mxIsComplex(prhs[3]) ||
        !mxIsDouble(prhs[4]) || mxIsComplex(prhs[4]) ||
        !mxIsDouble(prhs[5]) || mxIsComplex(prhs[5]))
    {
        mexErrMsgIdAndTxt("SOFOpt:InvalidInput", "A, B, C, Q, R and X0 must be real double arrays.");
    }
    if (!mxIsLogical(prhs[6]))
    {
        mexErrMsgIdAndTxt("SOFOpt:InvalidInput", "ConstraintGain must be a logical matrix.");
    }
    if (!mxIsDouble(prhs[7]) || mxIsComplex(prhs[7]))
    {
        mexErrMsgIdAndTxt("SOFOpt:InvalidInput", "ConstraintGainValues must be a real double matrix.");
    }

#ifdef DEBUG
    printf("Start reading matrices...\n");
#endif

    // Get the input arguments
    double *A = mxGetPr(prhs[0]);
    int A_rows = mxGetM(prhs[0]);
    int A_cols = mxGetN(prhs[0]);

#ifdef DEBUG
    printf("Debug: A_rows = %d, A_cols = %d\n", A_rows, A_cols);
#endif

    double *B = mxGetPr(prhs[1]);
    int B_rows = mxGetM(prhs[1]);
    int B_cols = mxGetN(prhs[1]);

#ifdef DEBUG
    printf("Debug: B_rows = %d, B_cols = %d\n", B_rows, B_cols);
#endif

    double *C = mxGetPr(prhs[2]);
    int C_rows = mxGetM(prhs[2]);
    int C_cols = mxGetN(prhs[2]);

#ifdef DEBUG
    printf("Debug: C_rows = %d, C_cols = %d\n", C_rows, C_cols);
#endif

    double *Q = mxGetPr(prhs[3]);
    int Q_rows = mxGetM(prhs[3]);
    int Q_cols = mxGetN(prhs[3]);

#ifdef DEBUG
    printf("Debug: Q_rows = %d, Q_cols = %d\n", Q_rows, Q_cols);
#endif

    double *R = mxGetPr(prhs[4]);
    int R_rows = mxGetM(prhs[4]);
    int R_cols = mxGetN(prhs[4]);

#ifdef DEBUG
    printf("Debug: R_rows = %d, R_cols = %d\n", R_rows, R_cols);
#endif

    double *X0 = mxGetPr(prhs[5]);
    int X0_size = mxGetNumberOfElements(prhs[5]);

#ifdef DEBUG
    printf("Debug: X0_size = %d\n", X0_size);
#endif

    // Check if the input matrices have the correct dimensions
    if (A_rows != A_cols)
    {
        mexErrMsgIdAndTxt("OutputFeedback:InvalidInput", "Matrix A must be square.");
    }
    if (B_rows != A_rows)
    {
        mexErrMsgIdAndTxt("OutputFeedback:InvalidInput", "Matrix B must have the same number of rows as A.");
    }
    if (C_cols != A_cols)
    {
        mexErrMsgIdAndTxt("OutputFeedback:InvalidInput", "Matrix C must have the same number of columns as A.");
    }
    if (Q_rows != A_rows || Q_cols != A_rows)
    {
        mexErrMsgIdAndTxt("OutputFeedback:InvalidInput", "Matrix Q must be square and have the same dimensions as A.");
    }

    mxLogical *ConstraintGainInput = mxGetLogicals(prhs[6]);
    int ConstraintGain_rows = mxGetM(prhs[6]);
    int ConstraintGain_cols = mxGetN(prhs[6]);
    mwSize ConstraintGain_count = mxGetNumberOfElements(prhs[6]);
    bool *ConstraintGain = mxMalloc(ConstraintGain_count * sizeof(bool));
    double *ConstraintGainValues = mxGetPr(prhs[7]);
    int ConstraintGainValues_rows = mxGetM(prhs[7]);
    int ConstraintGainValues_cols = mxGetN(prhs[7]);
    mwSize ConstraintGainValues_count = mxGetNumberOfElements(prhs[7]);
    mwSize constraint_index;

    if (R_rows != B_cols || R_cols != B_cols)
    {
        mexErrMsgIdAndTxt("SOFOpt:InvalidInput", "Matrix R must be square with dimensions matching the number of inputs.");
    }
    if (X0_size != A_rows)
    {
        mexErrMsgIdAndTxt("SOFOpt:InvalidInput", "X0 length must match the number of states.");
    }
    if (ConstraintGain_rows != B_cols || ConstraintGain_cols != C_rows)
    {
        mexErrMsgIdAndTxt("SOFOpt:InvalidInput", "ConstraintGain must have size size(B,2) x size(C,1).");
    }
    if (ConstraintGainValues_rows != B_cols || ConstraintGainValues_cols != C_rows)
    {
        mexErrMsgIdAndTxt("SOFOpt:InvalidInput", "ConstraintGainValues must have size size(B,2) x size(C,1).");
    }

    if (A == NULL || B == NULL || C == NULL || Q == NULL || R == NULL || X0 == NULL ||
        ConstraintGainInput == NULL || ConstraintGain == NULL || ConstraintGainValues == NULL)
    {
        mexErrMsgIdAndTxt("OutputFeedback:InvalidInput", "One or more input pointers are null.");
    }
    for (constraint_index = 0; constraint_index < ConstraintGain_count; ++constraint_index)
    {
        ConstraintGain[constraint_index] = ConstraintGainInput[constraint_index] != 0;
    }
    for (constraint_index = 0; constraint_index < ConstraintGainValues_count; ++constraint_index)
    {
        if (!mxIsFinite(ConstraintGainValues[constraint_index]))
        {
            mexErrMsgIdAndTxt("SOFOpt:InvalidInput", "ConstraintGainValues must contain only finite values.");
        }
    }

    bool use_P_precond = true;
    if (nrhs >= 9)
    {
        if (!mxIsLogicalScalar(prhs[8]))
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "use_P_precond must be a logical scalar");
        }
    
        use_P_precond = mxIsLogicalScalarTrue(prhs[8]);
    }

    double rho_alpha = 1e-6;
    if (nrhs >= 10)
    {
        if (!mxIsDouble(prhs[9]) || mxIsComplex(prhs[9]) || mxGetNumberOfElements(prhs[9]) != 1)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "rho_alpha must be a real double scalar");
        }

        rho_alpha = mxGetScalar(prhs[9]);
        if (!mxIsFinite(rho_alpha) || rho_alpha < 0.0)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "rho_alpha must be a non-negative finite scalar");
        }
    }

    double beta = 0.0; // 0 selects the default of the measure
    if (nrhs >= 11)
    {
        if (!mxIsDouble(prhs[10]) || mxIsComplex(prhs[10]) || mxGetNumberOfElements(prhs[10]) != 1)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "beta must be a real double scalar");
        }

        beta = mxGetScalar(prhs[10]);
        if (!mxIsFinite(beta) || beta <= 0.0)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "beta must be a positive finite scalar");
        }
    }

    double r = 1e-5;
    if (nrhs >= 12)
    {
        if (!mxIsDouble(prhs[11]) || mxIsComplex(prhs[11]) || mxGetNumberOfElements(prhs[11]) != 1)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "r must be a real double scalar");
        }

        r = mxGetScalar(prhs[11]);
        if (!mxIsFinite(r) || r < 0.0)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "r must be a non-negative finite scalar");
        }
    }

    double c = 500.0;
    if (nrhs >= 13)
    {
        if (!mxIsDouble(prhs[12]) || mxIsComplex(prhs[12]) || mxGetNumberOfElements(prhs[12]) != 1)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "c must be a real double scalar");
        }

        c = mxGetScalar(prhs[12]);
        if (!mxIsFinite(c) || c <= 0.0)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "c must be a positive finite scalar");
        }
    }

    double *Kx0 = NULL;
    int Kx0_rows = 0;
    int Kx0_cols = 0;
    if (nrhs >= 14)
    {
        mwSize kx0_index;
        mwSize kx0_count;
        if (!mxIsDouble(prhs[13]) || mxIsComplex(prhs[13]))
        {
            mexErrMsgIdAndTxt("SOFOpt:InvalidInput", "Kx0 must be an empty or finite real double matrix.");
        }
        kx0_count = mxGetNumberOfElements(prhs[13]);
        if (kx0_count > 0)
        {
            Kx0_rows = mxGetM(prhs[13]);
            Kx0_cols = mxGetN(prhs[13]);
            if (Kx0_rows != B_cols || Kx0_cols != A_rows)
            {
                mexErrMsgIdAndTxt("SOFOpt:InvalidInput", "Kx0 must have size size(B,2) x size(A,1).");
            }
            Kx0 = mxGetPr(prhs[13]);
            for (kx0_index = 0; kx0_index < kx0_count; ++kx0_index)
            {
                if (!mxIsFinite(Kx0[kx0_index]))
                {
                    mexErrMsgIdAndTxt("SOFOpt:InvalidInput", "Kx0 must contain only finite values.");
                }
            }
        }
    }


#ifdef DEBUG
    printf("Debug: Finished processing inputs.\n");
#endif

    const char *spectral_measure = "logsumexp";
    if (nrhs >= 15)
    {
        if (!mxIsDouble(prhs[14]) || mxIsComplex(prhs[14]) || mxGetNumberOfElements(prhs[14]) != 1 ||
            (mxGetScalar(prhs[14]) != 0.0 && mxGetScalar(prhs[14]) != 1.0))
        {
            mexErrMsgIdAndTxt("SOFOpt:InvalidInput", "The spectral measure must be 0 (LogSumExp) or 1 (energy trace).");
        }
        if (mxGetScalar(prhs[14]) == 1.0)
        {
            spectral_measure = "energytrace";
        }
    }

    OptimOutput_C result = SOFOpt_Solve_C(
        A, A_rows, A_cols, B, B_rows, B_cols, C, C_rows, C_cols,
        Q, Q_rows, Q_cols, R, R_rows, R_cols, X0, X0_size,
        Kx0, Kx0_rows, Kx0_cols,
        ConstraintGain, ConstraintGain_rows, ConstraintGain_cols,
        ConstraintGainValues, ConstraintGainValues_rows, ConstraintGainValues_cols,
        use_P_precond, rho_alpha, beta, r, c, spectral_measure);

    if (result.Kx == NULL || result.Ky == NULL)
    {
        mxFree(ConstraintGain);
        mexErrMsgIdAndTxt("SOFOpt:SolverError", "%s", result.result);
    }

#ifdef DEBUG
    printf("Debug: Optimization completed.\n");
#endif

    // Create the output arguments
    plhs[0] = mxCreateDoubleMatrix(B_cols, A_rows, mxREAL);
    double *Kx_out = mxGetPr(plhs[0]);
    memcpy(Kx_out, result.Kx, B_cols * A_rows * sizeof(double));

    plhs[1] = mxCreateDoubleMatrix(B_cols, C_rows, mxREAL);
    double *Ky_out = mxGetPr(plhs[1]);
    memcpy(Ky_out, result.Ky, B_cols * C_rows * sizeof(double));

    plhs[2] = mxCreateDoubleScalar(result.init_cost);
    plhs[3] = mxCreateDoubleScalar(result.optim_cost);
    if (nlhs >= 5) {
        plhs[4] = mxCreateString(result.result);
    }

    // Free allocated memory
    free(result.Kx);
    free(result.Ky);
    mxFree(ConstraintGain);
}
