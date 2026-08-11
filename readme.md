### STRIDE Project README

#### 1. Usage Instructions

**Step 1:** Open Vivado

**Step 2:** In the `Tcl Console`, use the `cd` command to navigate to the directory containing the Tcl script and source files

**Step 3:** Run the `source` command to execute the Tcl script

**Example:**

```tcl
cd D:/test
source test.tcl
```

**Important Notes:**

- You must first change to the directory containing the Tcl file before running `source`
- Alternatively, you can use the GUI: `Tools -> Run Tcl Scripts...`, then select the desired Tcl file

---

#### 2. Differences Between Current Version and Paper Version

To facilitate debugging, the current code differs from the paper's implementation in the following aspects:

**Processing and Output Mode**

| Aspect | Paper Version | Current Version |
|--------|---------------|------------------|
| Processing Mode | Process data as it arrives; output results immediately | Wait until all data is received before starting verification; output results after all processing is complete |
| Output Content | Output only final matching results (accepting states) | Output all states to facilitate error tracing |
| Output Buffer | Results are first buffered in an output FIFO and released after all data is processed | Results are first buffered in an output FIFO and released after all data is processed |

**Resource Utilization**

- Due to the use of two large FIFOs for input and output buffering, the current version consumes significantly more BRAM resources than the paper version.
- However, the actual BRAM usage for core matching logic remains very low.

---

#### 3.Notes

- Vivado 2024.2 is required; otherwise, restoring the project will result in errors.
- Project files and recovery files cannot be in the same directory.
