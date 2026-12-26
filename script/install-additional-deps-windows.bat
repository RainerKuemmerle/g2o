@echo off
rem Install all the dependencies of g2o by vcpkg including the optional ones:
rem - spdlog: logging
rem - suitesparse-cholmod: solver based on CHOLMOD
rem - qtbase: Qt 6 for the visualization and g2o_viewer
rem
rem usage: install-additional-deps-windows.bat [directory of vcpkg] [triplet]

rem This also sets VCPKG_ROOT_DIR and VCPKG_DEFAULT_TRIPLET
call "%~dp0install-deps-windows.bat" %1 %2
if errorlevel 1 exit /b 1

rem ==============================
rem Install packages.
rem ==============================
echo installing the optional dependencies, compiling Qt takes a long time...
"%VCPKG_ROOT_DIR%\vcpkg.exe" install spdlog suitesparse-cholmod qtbase --triplet %VCPKG_DEFAULT_TRIPLET%
