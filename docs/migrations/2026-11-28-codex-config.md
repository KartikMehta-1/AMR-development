# Repository Codex configuration migration

Retain .codex/agents, .codex/skills and .agents/skills at their existing repository-relative paths. Their role/context/delegation and permission contracts are preserved by the preceding agentic-control commit. Integrate both commits together. No agent prompts are executed by this migration and no hardware authority changes.

Only repository configuration is included. Machine-wide C:/Users/Kartik/.codex settings, installed tools, authentication material and unrelated application workspace state are not part of this migration. Existing known-stale role source snapshots are preserved for explicit review, not automatically refreshed.
