# Issue a new release

This guide shows maintainers how to publish a new **manif** version `X.Y.Z`:
set the version, update the changelog, commit, tag, push, and create a GitHub release.

## Prerequisites

- Push access to `artivis/manif`.
- A clone whose `origin` remote is `artivis/manif`.
  The changelog links are built from the `origin` URL.
- A clean working tree on `devel`, with all release changes merged and pushed.
- `git` and Bash 4 or later.
- Optional: the [GitHub CLI](https://cli.github.com/) (`gh`). The last step also shows the web alternative.

## Steps

In all commands, replace `X.Y.Z` with the version you are releasing.
Run the commands from the repository root.

### 1. Check the preconditions

Switch to the release branch and update it, including the tags:

```bash
git switch devel
git pull --ff-only
git fetch --tags
```

Check that no tracked file has uncommitted changes, that the tag does not exist,
and that the changelog has no section for this version:

```bash
git status --porcelain --untracked-files=no
git tag --list X.Y.Z
grep '^X\.Y\.Z (' CHANGELOG.rst
```

All three commands must print nothing.

### 2. Set the version

Edit these files, if they exist:

- `CMakeLists.txt`: `project(manif VERSION X.Y.Z LANGUAGES CXX)`
- `package.xml`: `<version>X.Y.Z</version>`

Do not commit yet. The version and the changelog go into the same commit.

### 3. Update the changelog

Prepend the new section to `CHANGELOG.rst`:

```bash
tools/generate-changelog --next X.Y.Z --append --out CHANGELOG.rst
```

Run this command once. Because `X.Y.Z` is not tagged yet, the new section covers
the commits from the last version in `CHANGELOG.rst` to `HEAD`.

By default, the section lists only the merge commits in that range.
To list every commit, add `--all-commits`.
In both cases, the `Contributors` line names the authors of all commits in the range.

Review the new section:

```bash
git diff CHANGELOG.rst
```

Check in particular:

- The date in the heading is the date of the latest commit, not necessarily today.
- The section has the expected entries.
- Links of the form `` `#NNN <URL>`_ `` point to the right issue or pull request.
- No `#NNNNNN` inside backticks was turned into a broken link. Fix such lines by hand.
- The `Contributors` line lists the expected authors.

### 4. Commit the release

Commit the version files and the changelog together.
The commit message must be exactly the version,
because the changelog generator skips a commit whose subject equals the tag name.

```bash
git add CMakeLists.txt package.xml CHANGELOG.rst
git commit -m "X.Y.Z"
```

Leave out of `git add` any version file that does not exist.

### 5. Create the release tag

Create an annotated tag on the release commit:

```bash
git tag -a X.Y.Z -m "X.Y.Z"
```

Confirm that the tag points at the commit `X.Y.Z`:

```bash
git log -1 --oneline X.Y.Z
```

### 6. Push the branch and the tag

```bash
git push origin devel
git push origin X.Y.Z
```

Pushing the tag triggers the `release` workflow in `.github/workflows/release.yml`,
which builds the source distribution and the wheel.

### 7. Create the GitHub release

Extract the new section, without its heading, into a temporary notes file:

```bash
awk '/^X\.Y\.Z \(/{f=1; getline; next} /^[0-9]+\.[0-9]+\.[0-9]+ \(/{f=0} f' CHANGELOG.rst > release-notes.txt
```

The notes use reStructuredText links, but GitHub renders release descriptions as Markdown.
Edit `release-notes.txt` and replace each `` `#NNN <URL>`_ `` with `#NNN`,
which GitHub links automatically.

Create the release from the existing tag:

```bash
gh release create X.Y.Z --verify-tag --title "X.Y.Z" --notes-file release-notes.txt
rm release-notes.txt
```

To use the web interface instead of `gh`, open
`https://github.com/artivis/manif/releases/new`,
select the tag `X.Y.Z`, set the title to `X.Y.Z`,
paste the contents of `release-notes.txt` into the description, and publish.
Then delete `release-notes.txt`.

## Verify

- The [releases page](https://github.com/artivis/manif/releases) lists `X.Y.Z` as the latest release.
- The `release` workflow run for the tag in the [Actions tab](https://github.com/artivis/manif/actions/workflows/release.yml) succeeds.
- On `devel`, `CHANGELOG.rst` contains the `X.Y.Z` section,
  and `CMakeLists.txt` and `package.xml` state version `X.Y.Z`.

## Troubleshooting

- `error: could not determine next version after ...`: `--next X.Y.Z` is missing
  from the command in step 3. Run the command again with it.
- `error: could not determine last version from CHANGELOG.rst`: the file has no version
  heading of the form `X.Y.Z (YYYY-MM-DD)`. Check the file.
- `error: no version tags found`: the clone has no tags. Run `git fetch --tags`.
- `fatal: ambiguous argument '...HEAD'`: the tag for the last version in `CHANGELOG.rst`
  is missing locally. The generator still writes the file, but the new section is empty.
  Run `git restore CHANGELOG.rst` and `git fetch --tags`, then repeat step 3.
- `CHANGELOG.rst` has two `X.Y.Z` sections: step 3 ran twice.
  Run `git restore CHANGELOG.rst`, then repeat step 3.
- `gh release create` fails with `tag ... does not exist`: the tag was not pushed.
  Repeat step 6.

## Shortcut: prepare the release with a script

`tools/prepare-release` performs steps 2 to 5 for you.
Do step 1 first: the script does not check which branch you are on or whether it is up to date.

```bash
./tools/prepare-release -s   # or -m, -l
```

The script takes exactly one of these options and computes `X.Y.Z` from the latest version tag,
not from the version files. For example, if the latest tag is `0.0.5`:

| Option | Increments | New version |
| --- | --- | --- |
| `-s`, `--bump-minor` | `Z` | `0.0.6` |
| `-m`, `--bump-major` | `Y`, and resets `Z` | `0.1.0` |
| `-l`, `--bump-version` | `X`, and resets `Y` and `Z` | `1.0.0` |

The script:

1. Stops if `HEAD` is detached or already tagged as a release, tracked files have uncommitted changes,
   there is no version tag, or `CHANGELOG.rst` already has an `X.Y.Z` section.
2. Sets the version in `CMakeLists.txt` and `package.xml`, if they exist.
3. Runs the changelog generator with its default options, so the entries are merge commits only.
4. Commits the changes with the message `X.Y.Z`.
5. Creates the annotated tag `X.Y.Z` on that commit.
6. Prints the `git push --atomic origin <current-branch> X.Y.Z` command.
   It does not run it.

Review the commit, using the changelog checks from [step 3](#3-update-the-changelog):

```bash
git show HEAD
```

To fix something, edit the file, amend the commit, and move the tag to the new commit:

```bash
git commit -a --amend --no-edit
git tag -f -a X.Y.Z -m "X.Y.Z"
```

Then continue with [step 6](#6-push-the-branch-and-the-tag) to push
and create the GitHub release.

The checks in item 1 stop the script before it changes anything.
If the script fails before it commits, discard its partial changes before you run it again:

```bash
git restore --staged --worktree CMakeLists.txt package.xml CHANGELOG.rst
```

If only the tag failed, the release commit exists.
Create the tag as described in [step 5](#5-create-the-release-tag).

If it reports `could not set the version in FILE`, check that the file contains
the version line shown in [step 2](#2-set-the-version).
