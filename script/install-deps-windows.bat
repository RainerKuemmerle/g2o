@echo off
rem Install the dependencies of g2o by vcpkg. These are the packages which are
rem used by the CI, see .github/workflows/windows.yml
rem
rem usage: install-deps-windows.bat [directory of vcpkg] [triplet]

rem ----------------------------------
rem Locate vcpkg: argument, environment variables, or a sensible default.
rem VCPKG_ROOT is not considered, since the prompt of Visual Studio sets it to
rem its own copy of vcpkg which is not able to install individual packages.
rem ----------------------------------
if not "%~1"=="" set "VCPKG_ROOT_DIR=%~1"
if not defined VCPKG_ROOT_DIR if defined VCPKG_INSTALLATION_ROOT set "VCPKG_ROOT_DIR=%VCPKG_INSTALLATION_ROOT%"
if not defined VCPKG_ROOT_DIR set "VCPKG_ROOT_DIR=%USERPROFILE%\.vcpkg\vcpkg"
if not "%~2"=="" set "VCPKG_DEFAULT_TRIPLET=%~2"
if not defined VCPKG_DEFAULT_TRIPLET set "VCPKG_DEFAULT_TRIPLET=x64-windows"

if not exist "%VCPKG_ROOT_DIR%\vcpkg.exe" (
  echo vcpkg.exe not found in "%VCPKG_ROOT_DIR%", pass its directory as first argument
  exit /b 1
)

rem ==============================
rem Install packages.
rem ==============================
echo installing the dependencies for triplet %VCPKG_DEFAULT_TRIPLET%...
"%VCPKG_ROOT_DIR%\vcpkg.exe" install eigen3 nlohmann-json --triplet %VCPKG_DEFAULT_TRIPLET%
