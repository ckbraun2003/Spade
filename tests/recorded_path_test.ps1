<#
.SYNOPSIS
    Get-RecordedPath (engine\tools\viewer\recorded-path.ps1), the function capture-v1-baselines.ps1 uses to name the program in capture.json, on four cases.
    Run by the ctest RecordedPath.NamesTheProgramRelativeToTheRepositoryRootNeverAbsolute. No capture runs and no program is started: the paths need not exist.

.DESCRIPTION
    a  a program inside the repository root: the path relative to the root, forward slashes (the root with a trailing separator gives the same)
    b  a program outside the tree: its file name only
    c  the root given in a different case (upper, lower): the same answer as in a
    d  a program under the user's home folder, outside the tree: never absolute, never holding the home folder; here the file name. The home folder is
       read at run time ($env:USERPROFILE), never written in this file.
    Exits 1 on any failure and names the case; exits 0 otherwise.

.EXAMPLE
    powershell -ExecutionPolicy Bypass -File tests\recorded_path_test.ps1 <repo root> [<recorded-path.ps1 to test instead of the real one>]
#>
param([Parameter(Mandatory)] [string] $RepoRoot, [string] $Helper = '')
$ErrorActionPreference = 'Stop'
if (-not $Helper) { $Helper = Join-Path $RepoRoot 'engine\tools\viewer\recorded-path.ps1' }
. $Helper  # an ordinary dot-source: the function under test is the one the capture script uses

$problems = New-Object System.Collections.Generic.List[string]
function Expect([string] $Case, [string] $Got, [string] $Want) { if ($Got -cne $Want) { $problems.Add("${Case}: got '$Got', wanted '$Want'") | Out-Null } }
function Expect-True([string] $Case, [bool] $Ok, [string] $What) { if (-not $Ok) { $problems.Add("${Case}: $What") | Out-Null } }

$root = (Resolve-Path $RepoRoot).Path.TrimEnd('\')
$rel = 'build-ninja/release/bin/spade_viewer.exe'
$inTree = Join-Path $root ($rel.Replace('/', '\'))

# a
Expect 'a inside the root' (Get-RecordedPath $inTree $root) $rel
Expect 'a root with a trailing separator' (Get-RecordedPath $inTree ($root + '\')) $rel
Expect 'a a program at the root itself' (Get-RecordedPath (Join-Path $root 'Sandbox.exe') $root) 'Sandbox.exe'
# b
Expect 'b outside the tree' (Get-RecordedPath 'D:\somewhere\else\spade_viewer.exe' $root) 'spade_viewer.exe'
Expect 'b a sibling folder whose name starts like the root' (Get-RecordedPath ($root + '-other\bin\Sandbox.exe') $root) 'Sandbox.exe'
# c
Expect 'c root in upper case' (Get-RecordedPath $inTree $root.ToUpperInvariant()) $rel
Expect 'c root in lower case' (Get-RecordedPath $inTree $root.ToLowerInvariant()) $rel
# d
$home_dir = $env:USERPROFILE
if (-not $home_dir) { $home_dir = [Environment]::GetFolderPath('UserProfile') }
Expect-True 'd the home folder is known to the test' ([bool]$home_dir) 'neither $env:USERPROFILE nor the UserProfile folder is set'
if ($home_dir) {
    $underHome = Join-Path $home_dir 'recorded_path_test_other\bin\spade_viewer.exe'
    $got = Get-RecordedPath $underHome $root
    Expect-True 'd under the home folder, never absolute' (-not [IO.Path]::IsPathRooted($got)) "got '$got', an absolute path"
    Expect-True 'd under the home folder, never holding it' ($got.IndexOf($home_dir, [StringComparison]::OrdinalIgnoreCase) -lt 0) "got '$got', which holds the home folder"
    Expect 'd under the home folder' $got 'spade_viewer.exe'
}

if ($problems.Count -gt 0) {
    Write-Output ("recorded_path_test: FAILED {0} case(s):" -f $problems.Count)
    $problems | ForEach-Object { Write-Output "  $_" }
    exit 1
}
Write-Output 'recorded_path_test: ok'
exit 0
