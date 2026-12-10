# Acrobatic OA

A wrapper for Acrobatic AI core and training module

# Version 0.0.2
- Added world control

# Version 0.1.0
Near complete training control, with simple `ToyTrainer`.

## 0.1.1
Able to do a pre-demo train for hover milestone, no wind difficulty yet.

## 0.1.2
`user interrupted with ctrl-c (SIGINT)` is not a Failure, don't climb the restart ladder!
- Correctly added the mapping from AI core. Turn out before this the AI Core have the wrong (none) wrapper action mapping.
- Added wind control.
## 0.1.3
- Separate Agent observation and Ground Truth.
- Handle pipeline lag and stale observation after reset. AI expected to train with pipeline latency. Stale observation solved by a number of warm up frame after reset, which get ignore by the observation.

