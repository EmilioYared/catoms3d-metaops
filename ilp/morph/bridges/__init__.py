"""Adapters that turn a solved plan into something a simulator can execute.

The planner itself knows nothing about any simulator: it produces a plan as plain data (which
cells move where, in which step). Everything that knows about file formats, coordinate shifts or
another team's config schema lives here, one module per target. Adding a new execution target
means adding a file here and changing nothing in the solver.
"""
