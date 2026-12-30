#!/bin/bash

SOFOPTDIR=SOFOpt
if [ $1 = "MSVC" ]; then
	zip -r SOFOpt_Win64.zip \
		LICENSE \
		$SOFOPTDIR/LICENSE.md \
		$SOFOPTDIR/out/build/SOFOpt-MSVC/lib \
		$SOFOPTDIR/out/build/SOFOpt-MSVC/bin \
		$SOFOPTDIR/src/SOFOpt_LibItf.h \
		*.mex* \
		SOFOpt.m \
		SOFOptimoptions.m \
		SOFOpt_Build.m \
		SOFOpt_Clean.m \
		SOFOpt_Lib.c \
		SOFOpt_exec.c \
		SOFOpt_test.m \
		SOFOpt_require_control.m \
		SOFOpt_true_cost.m \
		SOFOpt_regularized_cost.m \
		SOFOpt_lsimplot.m \
		SOFOpt_ss2ss.m \
		SOFOpt_download_file.m \
		Examples
elif [ $1 = "Linux" ]; then
		zip -r SOFOpt_Linux.zip \
		LICENSE \
		$SOFOPTDIR/LICENSE.md \
		$SOFOPTDIR/out/build/SOFOpt-Linux/lib \
		$SOFOPTDIR/out/build/SOFOpt-Linux/bin \
		$SOFOPTDIR/src/SOFOpt_LibItf.h \
		*.mex* \
		SOFOpt.m \
		SOFOptimoptions.m \
		SOFOpt_Build.m \
		SOFOpt_Clean.m \
		SOFOpt_Lib.c \
		SOFOpt_exec.c \
		SOFOpt_test.m \
		SOFOpt_require_control.m \
		SOFOpt_true_cost.m \
		SOFOpt_regularized_cost.m \
		SOFOpt_lsimplot.m \
		SOFOpt_ss2ss.m \
		SOFOpt_download_file.m \
		Examples
else
	echo "Unsupported architecture"
	exit 1
fi

