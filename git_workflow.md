# 🛠 VIRO AMR — GIT WORKFLOW

This document defines the intentional version control strategy for the Viro AMR project. **Every Git action must be justified and documented.**

## 1. Repository Setup & Publishing
These commands were used to initialize the project and link it to GitHub:

```bash
# Initialize with main as default branch
git init -b main

# Add the GitHub remote
git remote add origin https://github.com/hazeezadebayo/viro_amr.git

# Set upstream and push initial history
git push -u origin main
```

## 2. Commit Conventions
We use **Conventional Commits** to maintain a clean and searchable history.

| Prefix | Use Case |
| :--- | :--- |
| `feat:` | A new feature (e.g., `feat: Add ICP docking`) |
| `fix:` | A bug fix (e.g., `fix: Resolve TF coordinate inversion`) |
| `docs:` | Documentation changes only |
| `refactor:` | Code change that neither fixes a bug nor adds a feature |
| `chore:` | Maintenance tasks (e.g., updating .gitignore) |

## 3. Daily Workflow
1.  **Stage Changes**: `git add .` (Check `git status` first!)
2.  **Commit**: `git commit -m "<prefix>: <description>"`
3.  **Deploy**: `git push origin main`

## 4. Safety & Recovery
> [!CAUTION]
> **DANGEROUS COMMANDS**
> - `git push --force`: Overwrites remote history. Avoid unless absolutely necessary for history cleaning.
> - `git reset --hard`: Deletes local uncommitted changes. Use with extreme caution.

### Common Recovery:
- **Undo last commit (keep changes)**: `git reset --soft HEAD~1`
- **Revert a specific commit**: `git revert <commit_hash>`
- **View action history**: `git reflog`

---
*Intentional Git Discipline — Follow ROS 2 Best Practices.*
