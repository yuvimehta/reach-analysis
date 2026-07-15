# Handwritten Architecture (Ours)

Robot reach (reachability) analysis pipeline for a workpiece surface. Source: whiteboard sketch.

## Overview

```mermaid
flowchart TD
    subgraph gen [Pose Generation]
        Mesh["3D Mesh"] --> Pts["Sample to 3D points"]
        Pts --> Clust["Cluster points by face"]
        Clust --> Norm["Normal at cluster center (wrt face)"]
        Norm --> Rev["Reverse normal z-axis (point toward robot)"]
        Rev --> Pose["Per-cluster Pose (x i + y j + z k)"]
    end
    Pose --> IK["Solve IK on pose"]
    IK -->|No solution| R1["RED"]
    IK -->|Yes / singular?| Lim["Joint motion exceeds soft limits?"]
    Lim -->|Yes| R2["RED"]
    Lim -->|No| Col["Collision with an object?"]
    Col -->|Yes| R3["RED"]
    Col -->|No| Blue["BLUE = reachable"]
    Col -.uses.-> cc
    subgraph cc [Collision check subroutine]
        P1["Collision params from URDF"] --> P2["Take joint angle, update collision matrix"]
        P2 --> P3["Build self-collision geometry"]
        P3 --> P4["Sample geometry to points"]
        P4 --> P5["Check if points share space with another mesh"]
    end
```

## Stage 1 - Pose generation

1. **3D Mesh** - input surface / workpiece.
2. **Sample to 3D points** - convert the mesh into a point cloud.
3. **Cluster points by face** - group points into face clusters.
4. **Normal at cluster center** - compute the surface normal at the center of each cluster, relative to the face.
5. **Reverse the normal z-axis** - flip the normal so it points back toward the robot; this becomes the tool approach direction.
6. **Per-cluster pose** - each cluster yields a full 6-DOF pose (position + orientation, `x i + y j + z k`).

Result: one target pose per cluster, fed into reach analysis.

## Stage 2 - Reach analysis (per pose)

Decision tree, evaluated for each target pose:

| Step | Condition | Outcome |
| --- | --- | --- |
| Solve IK on pose | No solution | RED |
| (IK solved, check singularity) | - | continue |
| Joint motion exceeds soft limits? | Yes | RED |
| Collision with an object? | Yes | RED |
| Otherwise | - | BLUE = reachable |

Outcome is **binary**: `RED = unreachable/invalid`, `BLUE = reachable`.

## Stage 3 - Collision-check subroutine

1. Read collision parameters from the URDF.
2. Take the current joint angle, update the collision matrix.
3. Build a self-collision geometry.
4. Sample that geometry into points.
5. Check whether those points share space with another mesh (self / environment collision).
