package dev.parksuho.quad.ui

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.lightColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.ui.graphics.Color

val Navy = Color(0xFF3D5888)
val Orange = Color(0xFFC55A11)
val Red = Color(0xFFC62828)
val Pale = Color(0xFFE8ECF3)
val Ink = Color(0xFF262626)
val Gray = Color(0xFF8A9099)
val Back = Color(0xFFF5F6F8)

@Composable
fun QuadTheme(content: @Composable () -> Unit) {
    MaterialTheme(
        colorScheme = lightColorScheme(
            primary = Navy, onPrimary = Color.White, primaryContainer = Pale, onPrimaryContainer = Navy,
            secondary = Orange, onSecondary = Color.White, error = Red, onError = Color.White,
            background = Back, onBackground = Ink, surface = Color.White, onSurface = Ink, surfaceVariant = Pale,
        ),
        content = content,
    )
}
