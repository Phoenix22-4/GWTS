package com.example.ui.theme

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable

private val GwtsDarkColorScheme = darkColorScheme(
    primary = AmberGold500,
    onPrimary = SlateNavy900,
    secondary = CyanHud400,
    onSecondary = SlateNavy900,
    tertiary = EmeraldOk500,
    background = SlateNavy900,
    onBackground = TextPrimaryLight,
    surface = SlateNavy800,
    onSurface = TextPrimaryLight,
    surfaceVariant = SlateNavy700,
    onSurfaceVariant = TextSecondaryMuted,
    error = CrimsonWarn500
)

@Composable
fun GwtsTheme(
    content: @Composable () -> Unit
) {
    MaterialTheme(
        colorScheme = GwtsDarkColorScheme,
        typography = Typography,
        content = content
    )
}
