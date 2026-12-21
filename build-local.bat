@echo off
setlocal
pushd "%~dp0" || exit /b 1
if exist "%PUBLIC%\wpilib\2026\jdk\bin\javac.exe" set "JAVA_HOME=%PUBLIC%\wpilib\2026\jdk"
if not exist "%JAVA_HOME%\bin\javac.exe" (
    echo Set JAVA_HOME to a JDK 17 installation and run this script again.
    popd
    exit /b 1
)
set "GRADLE_USER_HOME=%CD%\.gradle-local"
if exist "%CD%\.android-sdk\platforms\android-30\android.jar" (
    set "ANDROID_HOME=%CD%\.android-sdk"
    set "ANDROID_USER_HOME=%CD%\.android-sdk\.user"
)
call gradlew.bat --console=plain :TeamCode:testDebugUnitTest :TeamCode:assembleDebug %*
set "RESULT=%ERRORLEVEL%"
if "%RESULT%"=="0" echo APK written to TeamCode\build\outputs\apk\debug\TeamCode-debug.apk
popd
exit /b %RESULT%
