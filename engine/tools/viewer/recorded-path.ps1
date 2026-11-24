# Get-RecordedPath: how capture-v1-baselines.ps1 names the program a capture ran in capture.json (L-S34, 2026-11-23: no tracked file holds a host user
# folder path). Dot-sourced by that script and by tests/recorded_path_test.ps1, which pins the four cases below.
#
#   under the repository root   the path relative to the root, with forward slashes, e.g. build-ninja/release/bin/spade_viewer.exe
#   anywhere else               the file's name alone (never an absolute path, so never a user folder)
# The root is matched without regard to case (Windows paths) and with or without a trailing separator.
function Get-RecordedPath([string] $Path, [string] $Root) {
    $full = [IO.Path]::GetFullPath($Path)
    $base = [IO.Path]::GetFullPath($Root).TrimEnd('\', '/') + [IO.Path]::DirectorySeparatorChar
    if ($full.StartsWith($base, [StringComparison]::OrdinalIgnoreCase)) { return $full.Substring($base.Length).Replace('\', '/') }
    return [IO.Path]::GetFileName($full)
}
