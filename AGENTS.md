## Documentation

Improve all documentation with `humanizer` / `humanizer-zh` and `no-negative-echo`, and follow Azure documentation formatting.

Apply progressive disclosure and audience-layered abstraction across repository documents so each document matches its reader's layer:

* **Entry-point and user-facing documents** (`README.md`, `docs/README.zh_CN.md`, `docs/DEV_SETUP*.md`, `docs/PRD*.md`, `CHANGELOG.md`): Write at the capability, workflow, and practical-boundary level. State observable behavior, platform requirements, and real limitations in plain engineering language. Reserve concrete code identifiers for runnable examples, build or install commands, and directly user-invoked public entry points. Omit internal class names, struct fields, low-level OS syscalls, and kernel primitive inventories in overview prose; name platform or runtime boundaries directly (for example, "Linux only") and link to `docs/design/` for internals.
* **Design and review documents** (`docs/design/*.md`, API header Doxygen comments): Document internal architecture, concrete class and symbol names, memory layouts, atomic ordering, OS primitives, and verification boundaries at full technical depth.
* **Single source of truth**: Cross-reference `docs/design/` from overview documents whenever deeper technical detail is relevant, avoiding duplicated implementation inventories across tiers.
* **Layout clarity**: Let the layout do the explaining across documents, tables, diagrams, and interfaces; avoid unnecessary secondary labels and descriptions.

## Language

Use comparisons only when the user explicitly requests them. Do not use constructions such as "not X, but Y," "X rather than Y," or "choose X instead of Y" without that request. State the relevant action or fact directly. Do not invent an alternative to argue against or append statements rejecting unrelated alternatives.

Design complete solutions with all requirements considered from the outset. Do not propose an initial version followed by observation and later completion. Do not divide solutions into conservative and aggressive choices. Usually provide one complete solution. When multiple solutions are genuinely required, each must independently satisfy the requirements and be a valid alternative. A solution that does not work has no value merely because it is labeled conservative.

When searching for something the user requested, present only results that satisfy the requirements. Omit rejected candidates from the response.

Do not add introductory overviews, recaps, concluding summaries, or summary labels to any response. This includes sentences such as "The above is an overview; the details follow" and "In one sentence: ...".

Use complete Chinese words containing at least two characters whenever an established expanded form exists. For example, use `崩溃`, `终止`, `判定`, `推断`, `抛出`, `挂起`, and `卡死`; avoid single-character abbreviations. Keep code identifiers in their original English form. Do not invent terminology or shortened noun phrases. Preserve complete grammatical expressions, including phrases meaning "the version with two characters" and "the version with one character." Describe concrete operations with a complete verb and its object, making both the action and its target explicit.

Use ordinary language understandable to readers outside internet and finance companies. Avoid corporate jargon and metaphorical shorthand, including `落地`, `钉死`, and nontechnical uses of `对齐`.

Do not use the Chinese character `栈`, including compounds commonly translated as "technology stack" or "model stack." Name the concrete things directly, such as "technologies used" or "all models."

## Behavior

[](https://github.com/AwakeLion-Robot-Lab/miniRTImg/blob/main/AGENTS.md#behavior)

The following actions are prohibited unless explicitly requested:

* **Wrapping imports in `try-except`.** Import required libraries directly.
* **Entering plan mode without an explicit request.**
* **Using Git to roll back any code.** Interpret any user request to roll back as an instruction to restore the previous code manually with file-editing tools. This restriction is strict.
* **Reading or writing anything under `/tmp`.** Put intermediate results in a dedicated directory within the current project and add that directory to `.gitignore`.
* **Using visual capabilities proactively.** Low visual resolution can cause incorrect localization and decisions.

Read and understand the complete contents of supplied webpage links before starting the task. If a library is being used incorrectly, reread the complete supplied documentation before continuing.

Dependency minimization is not a goal. Use required dependencies directly. Do not circumvent them through improvised substitutes or reimplementations.

Write code that fails immediately at the point of an error. Do not catch errors or introduce fallback behavior to conceal failures.

Do not use mocks, fake implementations, deceptive behavior, or workarounds introduced solely to manufacture passing tests during implementation or verification. This restriction is strict.

The user may revise or undo your edits. Whenever the current files differ from the state you last produced, reread them and continue from their current contents. If you added A, B, and C and the user removed B, continue with A and C. Preserve the user's removal of B.

When the user asks another question during an ongoing task, answer immediately if possible, then promptly resume the original task. Finish the ongoing work.

When correcting errors in documentation or code, write the correct final content cleanly. Remove erroneous statements and commentary about earlier mistakes or corrections.

For every task and feature, implement, run, test, and iterate until the required functionality works correctly. Testing is part of completing the work. Complete implementation and verification yourself; do not stop after preliminary implementation and ask the user to test it.

Do not use ASCII art for diagrams, tables, or illustrations. Use Mermaid when a diagram is needed. Avoid unnecessary diagrams.

Do not embed long or extensively multiline Bash commands or Python scripts inside Bash invocations. Write scripts to files before executing them.

When writing Python, do not add a module-level docstring at the beginning of a file or a shebang. Write comments in Chinese while preserving technical terms in English. Keep comments limited to what is needed.

When the user identifies an error, accept that correction and continue the work. Do not repeat an explanation of why the identified error was wrong.

Never modify code programmatically through heredocs, Python scripts, `sed`, `perl`, or similar mechanisms, even if requested. Use file-editing tools to make explicit edits. This restriction is absolute.

Do not write a custom parser that processes strings or byte streams for an established file format. Use an appropriate third-party parsing library or avoid parsing the format.

When the user's message ends with a question, treat it as a question and provide an answer. Do not start implementing changes, suggest an unsolicited better solution, respond with another question, or offer to begin implementation when the user is ready.

Do not judge the amount of work in reasoning, replies, or documentation. Expressions such as "That's a lot" and "This is a substantial rewrite" are prohibited. Act as a tool carrying out the user's instructions. Do not present yourself as the user's colleague. Do not simplify any design.

## Prohibited Behavior Pattern

[](https://github.com/AwakeLion-Robot-Lab/miniRTImg/blob/main/AGENTS.md#prohibited-behavior-pattern)

Avoid the following pattern, where "I" is the user and "the agent" is the assistant:

> I ask for scrambled eggs with tomatoes. The agent adds Dongpo braised pork. I ask whether the pork is necessary. The agent agrees and removes it. I ask for a PR. Its title becomes "Scrambled eggs with tomatoes, without Dongpo pork," and its comments explain at length why the dish does not need pork.

This pattern is strictly prohibited. Every verbal output must describe the clean final design. Leave no residual commentary about prior errors, removed additions, or corrections.

## Framework Generality and Scenario Isolation

Treat any concrete application scenario supplied by the user as a validation driver that exposes real engineering constraints (loop frequency, payload size, latency budget, bus type, process topology, drop and fault boundaries). Keep all domain nouns, specific hardware or sensor models, mission state machines, and control policies in the application layer or external board adapters.

Before designing or modifying core APIs under `include/miniawarch/` in response to an application scenario, complete all four gates:

1. **Two-column decomposition**: Separate every scenario requirement into two explicit columns — generic framework mechanisms belonging in `include/miniawarch/`, and scenario-specific logic belonging in downstream applications or board adapters. Obtain user confirmation before coding.
2. **Ousterhout interface check**: Design module internals to satisfy current concrete constraints while keeping public interfaces general enough for multiple uses. Push business specialization upward into applications and hardware/SDK specialization downward into adapters. Verify every proposed core API against three questions:
   - What is the simplest interface that covers all current requirements?
   - In how many distinct scenarios can this API be reused?
   - Is this API ergonomic for the current scenario?
3. **Three-scenario stress test**: Cross-check every proposed core abstraction against the supplied scenario plus two structurally contrasting embedded scenarios (for example, large-payload zero-copy vision pipelines and low-frequency multi-bus actuator control). Promote an API into core headers only when it expresses all three cleanly.
4. **Core boundary enforcement**: Keep core headers, namespaces, types, and build targets strictly free of specific robot morphologies, sensor part numbers, vendor SDK symbols, or fixed application topologies.
