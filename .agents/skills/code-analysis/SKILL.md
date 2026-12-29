# Skill: Code Analysis

## Trigger
Use for architecture tracing, correctness review, suspicious logic, cross-file behavior, hidden coupling, execution-flow analysis, or blast-radius assessment.

## Objective
Construct an evidence-based model of the relevant code before proposing changes.

## Procedure
1. Identify the behavior or engineering question.
2. Locate entry points and relevant call graph.
3. Identify state, data flow, configuration and external dependencies.
4. Inspect tests and similar implementations.
5. Check invariants, boundary conditions, error paths, timing and numerical behavior.
6. Separate verified facts from inference.
7. Identify the smallest code region governing the behavior.
8. Propose the smallest coherent change.

## Output
Report execution path, governing issue, evidence, affected interfaces, uncertainty, recommended change and verification plan.
