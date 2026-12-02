Release verification
====================

The tagged v1.1.0 verification is archived in ``validation_summary.json`` and
``experiments/results``. The SoftwareX snapshot updates three of the nine
standard examples. The original fixtures in ``cpp/tests/reference`` still
exercise the tagged configurations. See ``experiments/README.rst`` for
re-creating the current paired results and derivative evidence.

In MATLAB R2023b from the package root::

   addpath('matlab/tools');
   setup_ddpack('IncludeExamples',true,'IncludeBenchmarks',true);
   run_all_tests;
   run_publication_examples('OutputDir',fullfile(pwd,'artifacts','my_examples'),'Visible',false,'QuickMode',false);

For the native library, configure/build with CMake and run CTest as described
in the root README. CTest includes physical/discrete acceptance, fresh-reference
parity, source integrity, actual-merit decisions, numerical safeguards,
derivative counterexamples and Unicode paths. Build an installed-library
consumer with ``cpp/tests/consumer`` to check installation.

The submission snapshot passed 100 MATLAB tests and nine CTest tests on Windows.
Each derivative audit used 81 matched probes (1,755 checks in MATLAB and 1,314
in C++). The paired numerical and timing results are in
``experiments/standard_case_results``, along with the test summary and current
source hashes. Follow ``experiments/README.rst`` to reproduce the measurements.

Passing regression tests do not establish arbitrary-grid or initialization
robustness, global convergence, continuous endpoints for every model, or safety
certification. The thermal endpoint can exceed its tolerance after continuous
propagation. The tested pendulum braking case meets its endpoint tolerance.
