#!/bin/bash

SOFOPTDIR=SOFOpt
if [ $1 = "MSVC" ]; then
	zip -r SOFOpt_Win64.zip \
		LICENSE \
		$SOFOPTDIR/LICENSE.md \
		$SOFOPTDIR/out/build/SOFOpt-MSVC/lib \
		$SOFOPTDIR/out/build/SOFOpt-MSVC/bin \
		*.mex* \
		SOFOpt.m \
		SOFOptimoptions.m \
		Examples
elif [ $1 = "Linux" ]; then
		zip -r SOFOpt_Linux.zip \
		LICENSE \
		$SOFOPTDIR/LICENSE.md \
		$SOFOPTDIR/out/build/SOFOpt-Linux/lib \
		$SOFOPTDIR/out/build/SOFOpt-Linux/bin \
		*.mex* \
		SOFOpt.m \
		SOFOptimoptions.m \
		Examples
else
	echo "Unsupported architecture"
	exit 1
fi

