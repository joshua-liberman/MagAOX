# Task Description
The Hamamatsu Orca Fire image stream is failing after a few seconds.

## Problem Statement
- The Orca Fire image stream crashes within a few seconds of being toggled to the "On" state.
## Discussion
- Identify the source of the stream failure
- Handle any dropped frames in the stream without killing the stream outright

- the specific error message is:

``
2026-12-04T01:02:11.899032000 INFO Capture left BUSY state (status=False lasterr=-2147479801) (camfire:stream_thread:1429)
INFO:camfire:Capture left BUSY state (status=False lasterr=-2147479801)

``

## Requirements
- Camera should be able to stream continuously without any pauses when toggled to the "On" state
## Tests and Metrics
- Add test to verify that the Orca Fire can run uninterrupted
## Scope and Caveats

# Instructions to Agent
<!-- Specific instructions for the agent.  Below is our standard, but you can modify it as needed. -->

Analyze the above task and create a plan to implement a solution.  Document your findings below under "Agent Findings and Plan".  The comments under each heading provide guidance.  Keep this document up to date as you work.

Review AGENTS.md.  Do not alter any text above the "Agent Findings and Plan" below.  Do not begin implementation until the user has reviewed the plan and answered any questions.

# Agent Findings and Plan
<!-- This section will be filled out by the agent -->

## Task Summary

## Key Assumptions
<!-- The agent should list any assumptions they have made -->

## Requirements
<!-- The agent should list the requirements to which they are planning -->


## Questions and Points of Clarification
<!-- The agent should list any open issues requiring user clarification -->



## Follow-up and Edge Cases
<!-- The agent should list any planned follow up and any edge cases that are not addressed -->

## Execution Notes

