APB Registers & FFT IP
📌 Overview

This repository contains the implementation of the apb_fft_registers module and a FFT (Fast Fourier Transform) core.
The goal of this project is to provide a simple and efficient interface to configure and control the execution of the FFT through the AMBA APB (Advanced Peripheral Bus).

🔧 apb_fft_registers — Module Description

The apb_fft_registers module acts as a bridge between the PULPissimo SoC and the FFT IP.
It provides a set of memory-mapped registers that allow:

Configuring operating parameters

Starting the FFT execution

Monitoring status and control signals

Writing and reading data

🌀 FFT — Description

The FFT implemented in this project is a digital core optimized for embedded applications that require fast transformations in the frequency domain.

🔍 FFT Features:

Supports sizes such as 512 points

Fixed-point numerical representation (e.g., Q16.16)
