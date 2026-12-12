@echo off
call "D:\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
if errorlevel 1 exit /b %errorlevel%
cl /nologo /W4 /utf-8 /std:c11 /TC ..\..\host-tests\course_test.c ..\Nav\course.c /Fe:course_test.exe
if errorlevel 1 exit /b %errorlevel%
course_test.exe
exit /b %errorlevel%

