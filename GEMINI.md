# GEMINI.md — TERRA-HEX Workspace Instructions

Also follow all engineering invariants, interface contracts, and build/test commands in `AGENTS.md`.

## Session Continuity & Progress Logging

- **Single Source of Truth:** Track project progress in one living file: `docs/daily-progress-log.md`. Do not create duplicate handoff files (such as a separate `HANDOFF.md`).
- **Auto-Read at Session Start:** At the start of every new chat (in either the Antigravity App or the Antigravity IDE), read `docs/daily-progress-log.md` first to catch up on current status, key decisions, open blockers, and next steps before suggesting or starting work.
- **When to Update (Semi-Automatic):** Update `docs/daily-progress-log.md` after meaningful milestones (completed features, bug fixes, verified test runs, or major design decisions) and whenever the user says they are wrapping up or switching chats/tools. Do **not** update the log after minor Q&A messages.
- **Safe Multi-Chat Editing:** Always read `docs/daily-progress-log.md` right before editing it so you never overwrite updates logged by another chat session.
- **Keep Entries Short & Scannable:**
  - Merge multiple updates from the same day into a single `### YYYY-MM-DD` section (aim for ~10–15 concise bullet lines per day, not raw chat transcripts).
  - Always distinguish **verified facts/tests run** from **unverified assumptions or pending ideas**.
  - When the file grows past ~300–400 lines, move older weeks/months into `docs/archive/progress-YYYY-MM.md` so the active log stays small and fast to read.
- **Code Comments & Git History:**
  - Inside code files, write short comments only to explain **why** a non-obvious rule or workaround exists — never write date-stamped diary/changelog comments inside code.
  - Use **Git commits** (labeled save points) to record detailed file-by-file history so the project stays recoverable even if a session log update is missed.
