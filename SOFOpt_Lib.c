/**
 * [Kx_out, Ky_out, init_cost, optim_cost, result] = OutputFeedback(A, B, C, Q, R, X0, Structure)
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
 *   Structure: Logical matrix defining the structure of the feedback gain
 *   use_P_precond: optional logical scalar, default true
 *   rho_alpha: optional double scalar, default 1e-6
 *
 * Outputs:
 *   Kx_out: State feedback gain matrix of the output feedback solution
 *   Ky_out: Output feedback gain matrix
 *   init_cost: LQR full state feedback cost
 *   optim_cost: Output feedback cost
 *   result: Solver result string
 *
 * To display this help message, call the function with a single string argument:
 *   OutputFeedback('help')
 */
#include "mex.h"
#include <SOFOpt_LibItf.h>
#include <stdlib.h>
#include <string.h>

// Function help message
void printHelp() {
    mexPrintf("Usage: [Kx_out, Ky_out, init_cost, optim_cost, result] = OutputFeedback(A, B, C, Q, R, X0, Structure, use_P_precond, rho_alpha, beta, r, c)\n");
    mexPrintf("Inputs:\n");
    mexPrintf("  A: State matrix (real double square matrix)\n");
    mexPrintf("  B: Input matrix (real double matrix with rows matching A)\n");
    mexPrintf("  C: Output matrix (real double matrix with columns matching A)\n");
    mexPrintf("  Q: State weighting matrix (real double square matrix matching A dimensions)\n");
    mexPrintf("  R: Input weighting matrix (real double matrix)\n");
    mexPrintf("  X0: Initial state vector (real double vector)\n");
    mexPrintf("  Structure: Logical matrix defining the structure of the feedback gain\n");
    mexPrintf("  use_P_precond: use P ARE matrix as preconditioner (logical scalar, optional)\n");
    mexPrintf("  rho_alpha: spectral abscissa safety ratio (double scalar, optional, default 1e-6)\n");
    mexPrintf("  beta: spectral abscissa smoothing softmax parameter (double scalar, optional, default 100)\n");
    mexPrintf("  r: Performance index relative safety shift (double scalar, optional, default 1e-5)\n");
    mexPrintf("  c: Performance index smoothing ratio (double scalar, optional, default 500)\n");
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

    if (nrhs < 7 || nrhs > 12)
    {
        mexErrMsgIdAndTxt("MATLAB:OutputFeedback:invalidNumInputs", "Seven to twelve input arguments required.");
    }
    if (nlhs < 4 || nlhs > 5)
    {
        mexErrMsgIdAndTxt("MATLAB:OutputFeedback:invalidNumOutputs", "Four or five output arguments required.");
    }

    if (!mxIsDouble(prhs[0]) || mxIsComplex(prhs[0]))
    {
        mexErrMsgIdAndTxt("OutputFeedback:InvalidInput", "A must be a real double matrix.");
    }
    if (!mxIsLogical(prhs[6]))
    {
        mexErrMsgIdAndTxt("OutputFeedback:InvalidInput", "Structure must be a logical matrix.");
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

    bool *Structure = mxGetLogicals(prhs[6]);
    int Structure_rows = mxGetM(prhs[6]);
    int Structure_cols = mxGetN(prhs[6]);

    if (A == NULL || B == NULL || C == NULL || Q == NULL || R == NULL || X0 == NULL || Structure == NULL)
    {
        mexErrMsgIdAndTxt("OutputFeedback:InvalidInput", "One or more input pointers are null.");
    }

    bool use_P_precond = true;
    if (nrhs >= 8)
    {
        if (!mxIsLogicalScalar(prhs[7]))
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "use_P_precond must be a logical scalar");
        }
    
        use_P_precond = mxIsLogicalScalarTrue(prhs[7]);
    }

    double rho_alpha = 1e-6;
    if (nrhs >= 9)
    {
        if (!mxIsDouble(prhs[8]) || mxIsComplex(prhs[8]) || mxGetNumberOfElements(prhs[8]) != 1)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "rho_alpha must be a real double scalar");
        }

        rho_alpha = mxGetScalar(prhs[8]);
        if (!mxIsFinite(rho_alpha) || rho_alpha < 0.0)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "rho_alpha must be a non-negative finite scalar");
        }
    }

    double beta = 100.0;
    if (nrhs >= 10)
    {
        if (!mxIsDouble(prhs[9]) || mxIsComplex(prhs[9]) || mxGetNumberOfElements(prhs[9]) != 1)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "beta must be a real double scalar");
        }

        beta = mxGetScalar(prhs[9]);
        if (!mxIsFinite(beta) || beta <= 0.0)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "beta must be a positive finite scalar");
        }
    }

    double r = 1e-5;
    if (nrhs >= 11)
    {
        if (!mxIsDouble(prhs[10]) || mxIsComplex(prhs[10]) || mxGetNumberOfElements(prhs[10]) != 1)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "r must be a real double scalar");
        }

        r = mxGetScalar(prhs[10]);
        if (!mxIsFinite(r) || r < 0.0)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "r must be a non-negative finite scalar");
        }
    }

    double c = 500.0;
    if (nrhs >= 12)
    {
        if (!mxIsDouble(prhs[11]) || mxIsComplex(prhs[11]) || mxGetNumberOfElements(prhs[11]) != 1)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "c must be a real double scalar");
        }

        c = mxGetScalar(prhs[11]);
        if (!mxIsFinite(c) || c <= 0.0)
        {
            mexErrMsgIdAndTxt("OutputFeedback:InvalidInput",
                              "c must be a positive finite scalar");
        }
    }


#ifdef DEBUG
    printf("Debug: Finished processing inputs.\n");
#endif

    // Call the Optim_KxOut_C function
    OptimOutput_C result = Optim_KxOut_C(A, A_rows, A_cols, B, B_rows, B_cols, C, C_rows, C_cols, Q, Q_rows, Q_cols, R, R_rows, R_cols, X0, X0_size, Structure, Structure_rows, Structure_cols, use_P_precond, rho_alpha, beta, r, c);

    if (result.Kx == NULL || result.Ky == NULL)
    {
        mexErrMsgIdAndTxt("OutputFeedback:SolverError", result.result);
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
}
