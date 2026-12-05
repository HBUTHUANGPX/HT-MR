#pragma once
namespace htmr::emr {
// argv[0] is the command; returns 0 on success/help and 1 on input/I/O errors.
// Native equivalent of scripts/eval/compare_dexterous_runs.py.
int compare_dexterous_main(int argc, char **argv);
} // namespace htmr::emr
