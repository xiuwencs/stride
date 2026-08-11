# File-436 Demo


This demo demonstrates the complete processing flow of STRICE
using file 436 as a representative input trace.


## Input File


436-www.telegram.org.txt.bin


The file is a preprocessed 32-bit token stream containing
literal and pointer tokens.


## Generate Simulation Stimulus


To regenerate the simulation stimulus:


cd scripts

python generate_tb.py


The generated file is:

generated/generated_436_stimulus.vh


## Run Simulation


1. Open Vivado 2024.2

2. Restore project:


source project_3.tcl


3. Run:


source demo_436/run_436_demo.tcl


## Expected Result


The simulation finishes successfully after all tokens
are processed.