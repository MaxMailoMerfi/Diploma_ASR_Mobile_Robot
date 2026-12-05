@echo off
chcp 65001 >nul
title Copy BIN file

REM --- Перехід до кореня проєкту ---
cd /d "%~dp0\.."
echo Шлях: %cd%

REM --- Ім'я кореневої папки проєкту (там, де лежить build) ---
for %%d in ("%cd%") do set "PROJ=%%~nxd"
echo Проєкт: %PROJ%

REM --- Пошук BIN файлу у build, чиє ім'я починається з назви кореня ---
set "SRC="
for /r "build" %%f in ("%PROJ%*.ino.bin") do (
    set "SRC=%%f"
    echo Знайдено: %%f
)

REM --- Перевірка і копіювання ---
if defined SRC (
    setlocal enabledelayedexpansion

    REM --- Ім'я файлу для копіювання: НазваКореня.bin ---
    set "DST=%PROJ%.bin"

    REM --- Видаляємо старий файл, якщо є ---
    if exist "!DST!" (
        echo Видаляємо старий файл: !DST!
        del /f /q "!DST!"
    )

    REM --- Копіюємо новий файл ---
    copy /Y "!SRC!" "!DST!" >nul
    if errorlevel 1 (
        echo ПОМИЛКА: Не вдалося скопіювати файл!
    ) else (
        echo УСПIШНО: BIN файл скопiйовано як "!DST!"!
    )

    endlocal
) else (
    echo ПОМИЛКА: BIN файл "%PROJ%*.bin" не знайдено в build\
)

REM --- Завершуємо без очікування ---
exit