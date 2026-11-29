# Semantic Interfaces

## Description

A semantic interface specializes an ordinary interface or another semantic
interface. Set `redefines` to the fully qualified name of its immediate parent.
The chain must terminate at an ordinary interface. The loader retries specs
whose parents have not loaded yet; unresolved chains are not registered.
Use a fresh Capabilities2 database when adopting this schema. Older database
files are not migrated automatically.

Remappings are applied from the ordinary interface through each semantic layer
in order, then through the selected provider. A child remapping therefore acts
on the name exposed by its parent. The closest non-empty `global_namespace`
wins; namespaces are not concatenated.

Runnable discovery prefers providers that directly implement the requested
semantic interface, falling back to the closest ancestor with valid providers.
An explicit provider can be selected on the same ancestor-descendant chain,
including an explicit specialized provider for a generic launch dependency.
Providers on sibling chains are incompatible. Inheritance does not change a
provider's `depends_on` bindings or who owns the launch it starts.

## Semantic Interface

```yaml
# the empty capability is an example of a capability interface
# redefines the empty interface
%YAML 1.1
---
name: not_empty
spec_type: semantic_interface
spec_version: 1
description: the not empty semantic empty interface
redefines: std_capabilities/empty
global_namespace: not
remappings:
  parameters:
    "empty": "not_empty"
  topics:
    "empty": "not_empty"
  services:
    "empty": "not_empty"
  actions:
    "empty": "not_empty"

# the below keys are optional

# relations are also available for semantic interfaces
relations:
  # these relations are built into the semantic interface spec version 1
  - subject: std_capabilities/empty
    predicate: redefines
    object: std_capabilities/not_empty
  - subject: std_capabilities/empty
    predicate: remaps
    object: std_capabilities/not_empty

```
