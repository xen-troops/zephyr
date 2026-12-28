Zephyr Ztest Framework Requirements
===================================

Test registration and execution
-------------------------------

`ZtestRQ~test_registration_and_execution~1`

Description:
Ztest shall register every test suite declared with ``ZTEST_SUITE`` and
every test declared with ``ZTEST``, discover them at run time, execute
every test of every registered suite exactly once per run, and attribute
each test to the suite that declares it.

Rationale:
To declare tests only through these macros and never call them directly.

Alphanumerical execution order
------------------------------

`ZtestRQ~alphanumerical_execution_order~1`

Description:
Ztest shall execute the tests of a suite in alphanumerical order of their
names, irrespective of their order of declaration in the source file.

Rationale:
To make a run reproducible and a log comparable between runs.

Suite callbacks
---------------

`ZtestRQ~suite_callbacks~1`

Description:
Ztest shall invoke the ``setup`` callback of a suite exactly once before
the first test of that suite, the ``before`` callback once before each
test, the ``after`` callback once after each test, and the ``teardown``
callback exactly once after the last test.

Rationale:
To establish a precondition shared by the suite.

Satisfied condition is transparent
----------------------------------

`ZtestRQ~satisfied_condition_is_transparent~1`

Description:
Ztest shall let a test continue, and produce no diagnostic output, when
the condition of a ``zassert_*`` or ``zassume_*`` macro is satisfied.

Rationale:
To distinguish a test from a failing one.

Violated assertion fails and aborts the test
--------------------------------------------

`ZtestRQ~violated_assertion_fails_test~1`

Description:
Ztest shall report a test as failed when the condition of a ``zassert_*``
macro in it is violated, and never report such a test as passed.

Rationale:
To detect defect test and place into report.

Failure isolated to its test
----------------------------

`ZtestRQ~failure_isolated_to_its_test~1`

Description:
Ztest shall execute and report the remaining tests of a suite after an
assertion in one of its tests has been violated, and attribute each
verdict to the test that produced it.

Rationale:
To not hide the result of the others tests.

Inclusive range bounds
----------------------

`ZtestRQ~inclusive_range_bounds~1`

Description:
Ztest shall accept the boundary values of the range given to
``zassert_within`` and ``zassert_between_inclusive``, and treat a value
one step outside that range as a violation.

Rationale:
To check values ranges.

Diagnostic content
------------------

`ZtestRQ~diagnostic_content~1`

Description:
Ztest shall report, for a violated assertion or assumption, the source
file, the line number, the name of the test or callback concerned, the
reason for the failure and the message supplied at the call site.

Rationale:
The console output is the only evidence of the failure.

Test skipping
-------------

`ZtestRQ~test_skipping~1`

Description:
Ztest shall terminate the test body at the point at which a ``zassume_*``
macro is violated or ``ztest_test_skip()`` is called, and report that
test as skipped, neither as failed nor as passed.

Rationale:
An unmet precondition means the test could not be run.

Test and suite results
----------------------

`ZtestRQ~test_and_suite_results~1`

Description:
Ztest shall report each executed test individually on the console with
the verdict corresponding to its outcome, report for each suite the
number of passed, failed and skipped tests.

Rationale:
To derive a test report from these lines.

Project verdict
---------------

`ZtestRQ~project_verdict~1`

Description:
Ztest shall report the overall result of a test binary as failed when
at least one test failed, and as successful when all tests passed or
were skipped and every registered suite was executed.

Rationale:
To derive a test report from these lines.
