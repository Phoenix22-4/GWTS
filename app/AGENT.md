# Project Architecture Rule: Pure C++ Game & UI

1. **Kotlin is strictly an Android thin shell.** Do NOT add Jetpack Compose UI, Android View layouts, game logic, math, physics, HUD widgets, gauges, maps, career/home/showroom screens, or state management in Kotlin (`app/src/main/java/`).
2. **Only these 5 thin Android bridge files may exist in `app/src/main/java/com/example/`:**
   - `MainActivity.kt` (lifecycle, fullscreen surface, soft keyboard bridge)
   - `gwts/bridge/EngineBridge.kt` (Kotlin->JNI static binding)
   - `gwts/bridge/GwtsNativeEngine.kt` (Kotlin->JNI forwarding)
   - `gwts/career/CareerCloudBridge.kt` (Firebase/Google Sign-In bridge)
   - `gwts/render/GwtsSurfaceView.kt` (GLSurfaceView + touch/IMU forwarding)
3. **100% of the game engine, simulation, cameras, physics, career UI, HUD, gauges, GPS minimap, and menus MUST be implemented in C++20 inside `app/src/main/cpp/`.**
