# Agent cloud, review and autos rules (MRT3216-2027-Testy)

Moved here from `AGENTS.md` so the file agents load every session stays short. `AGENTS.md` points here, and the shared workflow rules are in its shared block (full text: `node_modules/agent-workflow/rules/shared-rules-detail.md`).

- Reviews: docs-only PRs get none. Other PRs follow the shared block: the dispatch PC posts the
  `agent-workflow/review` check and a cloud thread waits for it instead of reviewing its own work
  (`npm run review` is for a local session before pushing). Label a PR `high-risk` (or put
  `Tier: high-risk` in its body) for drive control, motor output and
  current limits, and odometry or vision pose fusion.
- **In the cloud**, run `./gradlew build` before every push. Set up first:
  - Submodule: `git submodule update --init --recursive`.
  - JDK 25, if `java -version` shows an older one: `apt-get update && apt-get install -y openjdk-25-jdk-headless`, then `export JAVA_HOME=/usr/lib/jvm/java-25-openjdk-amd64`.
  - `npm test` needs the private `agent-workflow` package. If `npm ci` can't fetch it, run `./gradlew build` directly and say in the PR body that the shared rules check was left to GitHub Actions CI.
  - Network access depends on the cloud environment. If the build can't download from the WPILib or vendor Maven hosts, write "Build: not run in cloud; GitHub Actions CI is the check" in the PR body.
- **Autos changes** (PathPlanner paths, auto commands) get a `Tier: high-risk` line in the PR body; the merge gate has no autos paths, so nothing else stops them.
- **Reviews:** a new Instinct Verdict naming the head SHA is needed after any re-push.
