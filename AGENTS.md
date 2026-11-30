# Repository instructions

- Public repository: `galeon-tech/autonomous-maritime-navigation`.
- Use only `Galeon Engineering <admin@galeonindustries.com>` as author and committer.
- Use only the `admin-galeon` GitHub account through the separate `~/.config/gh-galeon` configuration. Unset `GH_TOKEN` and `GITHUB_TOKEN` for these calls.
- Check repository root, remote, effective author/committer, and authenticated account before committing or publishing.
- Enable `.githooks`; never bypass or weaken identity checks. Disable inherited commit/tag signing until a project-specific signing identity is approved.
- Set `privacy.blockedPattern` in clone-local Git configuration to the private attribution strings that must not appear in commit messages. The message/push checks fail when it is missing. Never put those strings in tracked files.
- Do not copy parent repository history, research, application content, identities or private data into this repository.
- No personal attribution in messages, documentation, package metadata, generated artifacts or public GitHub interactions. Preserve legitimate upstream copyright notices when reusing code.
- Implement the agreed public 2D navigation benchmark, initially covering vessel dynamics, encounters, geometry, closed-loop replanning and explicitly scoped COLREG behaviour.
- Do not claim full COLREG compliance or field validation from simulation results.
