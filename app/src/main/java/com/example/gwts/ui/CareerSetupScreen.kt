package com.example.gwts.ui

import androidx.compose.animation.core.RepeatMode
import androidx.compose.animation.core.animateFloat
import androidx.compose.animation.core.infiniteRepeatable
import androidx.compose.animation.core.rememberInfiniteTransition
import androidx.compose.animation.core.tween
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.AccountCircle
import androidx.compose.material.icons.filled.Anchor
import androidx.compose.material.icons.filled.Business
import androidx.compose.material.icons.filled.CloudDone
import androidx.compose.material.icons.filled.CloudSync
import androidx.compose.material.icons.filled.Explore
import androidx.compose.material.icons.filled.Flight
import androidx.compose.material.icons.filled.LocalShipping
import androidx.compose.material.icons.filled.LocationCity
import androidx.compose.material.icons.filled.Shield
import androidx.compose.material.icons.filled.WorkspacePremium
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.OutlinedTextFieldDefaults
import androidx.compose.material3.Shapes
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.Typography
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.res.painterResource
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.Font
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.example.R
import com.example.gwts.career.CompanyEmblem
import com.example.gwts.career.PanEuropeanCatalog

// ETS2 Dark Charcoal / Slate Cockpit Palette + Amber-Gold & Sky-Blue Accents
val ObsidianSlate = Color(0xFF0B0F14)
val CharcoalPanel = Color(0xFF141B23)
val ElevatedSlate = Color(0xFF1C2631)
val SlateBorder = Color(0xFF2B3847)
val SlateBorderHighlight = Color(0xFF3F5266)

val AmberGold = Color(0xFFF59E0B)
val AmberSoftContainer = Color(0xFF2D210B)

val SkyBlueAccent = Color(0xFF38BDF8)
val SkyBlueContainer = Color(0xFF0E293B)

val EmeraldDrive = Color(0xFF22C55E)
val EmeraldDriveDark = Color(0xFF14532D)

val CrimsonAlert = Color(0xFFEF4444)
val CrimsonContainer = Color(0xFF3B1214)

val TextPrimary = Color(0xFFF1F5F9)
val TextSecondary = Color(0xFF94A3B8)

val RajdhaniFont = FontFamily(
    Font(R.font.rajdhani, FontWeight.Bold),
    Font(R.font.rajdhani, FontWeight.SemiBold),
    Font(R.font.rajdhani, FontWeight.Medium)
)

val InterFont = FontFamily(
    Font(R.font.inter, FontWeight.Normal),
    Font(R.font.inter, FontWeight.Medium),
    Font(R.font.inter, FontWeight.SemiBold),
    Font(R.font.inter, FontWeight.Bold)
)

val JetBrainsMonoFont = FontFamily(
    Font(R.font.jetbrains_mono, FontWeight.Medium),
    Font(R.font.jetbrains_mono, FontWeight.Bold)
)

val GwtsTypography = Typography(
    displayLarge = TextStyle(
        fontFamily = RajdhaniFont,
        fontWeight = FontWeight.Bold,
        fontSize = 36.sp,
        lineHeight = 40.sp,
        letterSpacing = 1.2.sp
    ),
    headlineMedium = TextStyle(
        fontFamily = RajdhaniFont,
        fontWeight = FontWeight.Bold,
        fontSize = 24.sp,
        lineHeight = 28.sp,
        letterSpacing = 0.8.sp
    ),
    titleLarge = TextStyle(
        fontFamily = RajdhaniFont,
        fontWeight = FontWeight.SemiBold,
        fontSize = 20.sp,
        lineHeight = 24.sp,
        letterSpacing = 0.5.sp
    ),
    titleMedium = TextStyle(
        fontFamily = InterFont,
        fontWeight = FontWeight.SemiBold,
        fontSize = 15.sp,
        lineHeight = 20.sp
    ),
    bodyLarge = TextStyle(
        fontFamily = InterFont,
        fontWeight = FontWeight.Normal,
        fontSize = 14.sp,
        lineHeight = 20.sp
    ),
    bodyMedium = TextStyle(
        fontFamily = InterFont,
        fontWeight = FontWeight.Normal,
        fontSize = 13.sp,
        lineHeight = 18.sp
    ),
    labelLarge = TextStyle(
        fontFamily = RajdhaniFont,
        fontWeight = FontWeight.Bold,
        fontSize = 14.sp,
        lineHeight = 18.sp,
        letterSpacing = 0.8.sp
    ),
    labelSmall = TextStyle(
        fontFamily = JetBrainsMonoFont,
        fontWeight = FontWeight.Medium,
        fontSize = 11.sp,
        lineHeight = 15.sp
    )
)

private val GwtsDarkColorScheme = darkColorScheme(
    primary = AmberGold,
    onPrimary = ObsidianSlate,
    primaryContainer = AmberSoftContainer,
    onPrimaryContainer = AmberGold,
    secondary = SkyBlueAccent,
    onSecondary = ObsidianSlate,
    secondaryContainer = SkyBlueContainer,
    onSecondaryContainer = SkyBlueAccent,
    tertiary = EmeraldDrive,
    onTertiary = ObsidianSlate,
    tertiaryContainer = EmeraldDriveDark,
    onTertiaryContainer = EmeraldDrive,
    background = ObsidianSlate,
    onBackground = TextPrimary,
    surface = CharcoalPanel,
    onSurface = TextPrimary,
    surfaceVariant = ElevatedSlate,
    onSurfaceVariant = TextSecondary,
    outline = SlateBorder,
    outlineVariant = SlateBorderHighlight,
    error = CrimsonAlert,
    onError = TextPrimary,
    errorContainer = CrimsonContainer,
    onErrorContainer = CrimsonAlert
)

val GwtsShapes = Shapes(
    extraSmall = RoundedCornerShape(4.dp),
    small = RoundedCornerShape(8.dp),
    medium = RoundedCornerShape(12.dp),
    large = RoundedCornerShape(16.dp),
    extraLarge = RoundedCornerShape(22.dp)
)

@Composable
fun GwtsTheme(content: @Composable () -> Unit) {
    MaterialTheme(
        colorScheme = GwtsDarkColorScheme,
        typography = GwtsTypography,
        shapes = GwtsShapes,
        content = content
    )
}

@Composable
fun SplashScreen(
    errorMessage: String? = null,
    onRetry: () -> Unit = {}
) {
    val pulseTransition = rememberInfiniteTransition(label = "splashPulse")
    val pulseAlpha by pulseTransition.animateFloat(
        initialValue = 0.55f,
        targetValue = 1.0f,
        animationSpec = infiniteRepeatable(
            animation = tween(durationMillis = 1200),
            repeatMode = RepeatMode.Reverse
        ),
        label = "pulseAlpha"
    )

    Box(
        modifier = Modifier
            .fillMaxSize()
            .background(ObsidianSlate)
    ) {
        Image(
            painter = painterResource(id = R.drawable.img_splash_transit_1796370431609),
            contentDescription = "Grand World Transit Simulator hero rig and driver",
            contentScale = ContentScale.Crop,
            modifier = Modifier.fillMaxSize()
        )

        Box(
            modifier = Modifier
                .fillMaxSize()
                .background(
                    Brush.horizontalGradient(
                        colors = listOf(
                            ObsidianSlate.copy(alpha = 0.94f),
                            ObsidianSlate.copy(alpha = 0.72f),
                            ObsidianSlate.copy(alpha = 0.25f)
                        )
                    )
                )
        )

        Box(
            modifier = Modifier
                .fillMaxSize()
                .background(
                    Brush.verticalGradient(
                        colors = listOf(
                            Color.Transparent,
                            ObsidianSlate.copy(alpha = 0.55f),
                            ObsidianSlate.copy(alpha = 0.96f)
                        )
                    )
                )
        )

        Column(
            modifier = Modifier
                .fillMaxSize()
                .safeDrawingPadding()
                .padding(horizontal = 28.dp, vertical = 22.dp),
            verticalArrangement = Arrangement.SpaceBetween
        ) {
            Row(
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.spacedBy(10.dp)
            ) {
                Surface(
                    color = AmberGold.copy(alpha = 0.16f),
                    shape = RoundedCornerShape(8.dp),
                    modifier = Modifier.border(1.dp, AmberGold.copy(alpha = 0.5f), RoundedCornerShape(8.dp))
                ) {
                    Row(
                        modifier = Modifier.padding(horizontal = 12.dp, vertical = 6.dp),
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.spacedBy(8.dp)
                    ) {
                        Icon(
                            imageVector = Icons.Filled.LocalShipping,
                            contentDescription = "Transit simulator emblem",
                            tint = AmberGold,
                            modifier = Modifier.size(18.dp)
                        )
                        Text(
                            text = "PAN-EUROPEAN REAL-LIFE SIMULATOR",
                            style = MaterialTheme.typography.labelSmall,
                            color = AmberGold
                        )
                    }
                }
            }

            Column(
                modifier = Modifier.widthIn(max = 560.dp),
                verticalArrangement = Arrangement.spacedBy(12.dp)
            ) {
                Text(
                    text = stringResource(id = R.string.app_name),
                    style = MaterialTheme.typography.displayLarge,
                    color = AmberGold,
                    fontWeight = FontWeight.Bold
                )
                Text(
                    text = stringResource(id = R.string.app_full_title),
                    style = MaterialTheme.typography.headlineMedium,
                    color = MaterialTheme.colorScheme.onBackground
                )
                Text(
                    text = "Portugal & UK to Russia & Turkey in one continuous real-world continent. Haul cargo across spline motorways, railways, ocean ferries, and regional airways with saved career state.",
                    style = MaterialTheme.typography.bodyLarge,
                    color = MaterialTheme.colorScheme.onSurfaceVariant
                )

                Spacer(modifier = Modifier.height(6.dp))

                Surface(
                    color = CharcoalPanel.copy(alpha = 0.88f),
                    shape = RoundedCornerShape(12.dp),
                    modifier = Modifier
                        .fillMaxWidth()
                        .border(1.dp, SlateBorder, RoundedCornerShape(12.dp))
                ) {
                    if (errorMessage != null) {
                        Row(
                            modifier = Modifier
                                .fillMaxWidth()
                                .padding(14.dp),
                            verticalAlignment = Alignment.CenterVertically,
                            horizontalArrangement = Arrangement.SpaceBetween
                        ) {
                            Text(
                                text = errorMessage,
                                style = MaterialTheme.typography.bodyMedium,
                                color = MaterialTheme.colorScheme.error,
                                modifier = Modifier.weight(1f)
                            )
                            Spacer(modifier = Modifier.width(12.dp))
                            Button(
                                onClick = onRetry,
                                colors = ButtonDefaults.buttonColors(containerColor = AmberGold),
                                modifier = Modifier
                                    .height(48.dp)
                                    .testTag("splash_retry_button")
                            ) {
                                Text("Retry", color = ObsidianSlate)
                            }
                        }
                    } else {
                        Row(
                            modifier = Modifier
                                .fillMaxWidth()
                                .padding(horizontal = 16.dp, vertical = 14.dp),
                            verticalAlignment = Alignment.CenterVertically,
                            horizontalArrangement = Arrangement.spacedBy(14.dp)
                        ) {
                            CircularProgressIndicator(
                                color = AmberGold,
                                strokeWidth = 3.dp,
                                modifier = Modifier.size(22.dp)
                            )
                            Icon(
                                imageVector = Icons.Filled.CloudSync,
                                contentDescription = "Cloud career check",
                                tint = SkyBlueAccent,
                                modifier = Modifier
                                    .size(20.dp)
                                    .alpha(pulseAlpha)
                            )
                            Text(
                                text = "Checking Career Session...",
                                style = MaterialTheme.typography.bodyMedium,
                                color = MaterialTheme.colorScheme.onSurface
                            )
                        }
                    }
                }
            }
        }
    }
}

@OptIn(ExperimentalLayoutApi::class)
@Composable
fun CareerSetupScreen(
    state: CareerUiState.NeedsOnboarding,
    onGoogleSignIn: () -> Unit,
    onCreateCareer: (driverName: String, companyName: String, emblem: CompanyEmblem, starterCityId: String, forceGuestMode: Boolean) -> Unit
) {
    LocalContext.current
    var driverName by rememberSaveable { mutableStateOf("") }
    var companyName by rememberSaveable { mutableStateOf("") }
    var selectedEmblemName by rememberSaveable { mutableStateOf(CompanyEmblem.LION_GOLD.name) }
    var selectedCityId by rememberSaveable { mutableStateOf("paris") }

    val selectedEmblem = CompanyEmblem.safeParse(selectedEmblemName)
    val selectedCity = PanEuropeanCatalog.cityById(selectedCityId)

    Box(
        modifier = Modifier
            .fillMaxSize()
            .background(ObsidianSlate)
            .safeDrawingPadding()
            .padding(16.dp)
    ) {
        Row(
            modifier = Modifier.fillMaxSize(),
            horizontalArrangement = Arrangement.spacedBy(16.dp)
        ) {
            Card(
                colors = CardDefaults.cardColors(containerColor = CharcoalPanel),
                shape = RoundedCornerShape(16.dp),
                modifier = Modifier
                    .weight(0.42f)
                    .fillMaxHeight()
                    .border(1.dp, SlateBorder, RoundedCornerShape(16.dp))
            ) {
                Column(modifier = Modifier.fillMaxSize()) {
                    Box(
                        modifier = Modifier
                            .fillMaxWidth()
                            .weight(0.52f)
                    ) {
                        Image(
                            painter = painterResource(id = R.drawable.img_splash_transit_1796370431609),
                            contentDescription = "Driver beside Pan-European transit vehicle",
                            contentScale = ContentScale.Crop,
                            modifier = Modifier.fillMaxSize()
                        )
                        Box(
                            modifier = Modifier
                                .fillMaxSize()
                                .background(
                                    Brush.verticalGradient(
                                        listOf(Color.Transparent, CharcoalPanel.copy(alpha = 0.92f))
                                    )
                                )
                        )
                        Column(
                            modifier = Modifier
                                .align(Alignment.BottomStart)
                                .padding(14.dp)
                        ) {
                            Text(
                                text = "GWTS CAREER OFFICE",
                                style = MaterialTheme.typography.labelSmall,
                                color = AmberGold
                            )
                            Text(
                                text = "Start Real-Life European Career",
                                style = MaterialTheme.typography.titleLarge,
                                color = MaterialTheme.colorScheme.onSurface
                            )
                        }
                    }

                    Column(
                        modifier = Modifier
                            .weight(0.48f)
                            .padding(14.dp)
                            .verticalScroll(rememberScrollState()),
                        verticalArrangement = Arrangement.spacedBy(10.dp)
                    ) {
                        if (state.isSignedIn) {
                            Surface(
                                color = EmeraldDrive.copy(alpha = 0.14f),
                                shape = RoundedCornerShape(10.dp),
                                modifier = Modifier
                                    .fillMaxWidth()
                                    .border(1.dp, EmeraldDrive.copy(alpha = 0.5f), RoundedCornerShape(10.dp))
                            ) {
                                Row(
                                    modifier = Modifier.padding(12.dp),
                                    verticalAlignment = Alignment.CenterVertically,
                                    horizontalArrangement = Arrangement.spacedBy(10.dp)
                                ) {
                                    Icon(
                                        imageVector = Icons.Filled.CloudDone,
                                        contentDescription = "Google account linked",
                                        tint = EmeraldDrive
                                    )
                                    Column {
                                        Text(
                                            text = "Cloud Save Active",
                                            style = MaterialTheme.typography.titleMedium,
                                            color = EmeraldDrive
                                        )
                                        Text(
                                            text = state.emailHint.ifBlank { "Google account linked" },
                                            style = MaterialTheme.typography.bodyMedium,
                                            color = MaterialTheme.colorScheme.onSurfaceVariant
                                        )
                                    }
                                }
                            }
                            Text(
                                text = "Every kilometer driven, bank balance, vehicle bay, and active freight contract is synced to your cloud profile so you always continue right where you left off.",
                                style = MaterialTheme.typography.bodyMedium,
                                color = MaterialTheme.colorScheme.onSurfaceVariant
                            )
                        } else {
                            Text(
                                text = "Choose How to Save Your Career",
                                style = MaterialTheme.typography.titleMedium,
                                color = MaterialTheme.colorScheme.onSurface
                            )
                            Text(
                                text = "GWTS is a continuous real-life vehicle simulator. Sign in with Google for cloud backup, or enter as a Guest now and link your Google account anytime later.",
                                style = MaterialTheme.typography.bodyMedium,
                                color = MaterialTheme.colorScheme.onSurfaceVariant
                            )
                            Button(
                                onClick = onGoogleSignIn,
                                enabled = !state.isBusy,
                                colors = ButtonDefaults.buttonColors(
                                    containerColor = SkyBlueAccent,
                                    contentColor = ObsidianSlate
                                ),
                                shape = RoundedCornerShape(10.dp),
                                modifier = Modifier
                                    .fillMaxWidth()
                                    .heightIn(min = 52.dp)
                                    .testTag("google_signin_button")
                            ) {
                                if (state.isBusy) {
                                    CircularProgressIndicator(
                                        color = ObsidianSlate,
                                        strokeWidth = 2.dp,
                                        modifier = Modifier.size(20.dp)
                                    )
                                    Spacer(modifier = Modifier.width(8.dp))
                                } else {
                                    Icon(
                                        imageVector = Icons.Filled.AccountCircle,
                                        contentDescription = "Continue with Google",
                                        modifier = Modifier.size(20.dp)
                                    )
                                    Spacer(modifier = Modifier.width(8.dp))
                                }
                                Text(
                                    text = stringResource(id = R.string.action_sign_in_google),
                                    style = MaterialTheme.typography.labelLarge
                                )
                            }
                            Surface(
                                color = ElevatedSlate,
                                shape = RoundedCornerShape(10.dp),
                                modifier = Modifier
                                    .fillMaxWidth()
                                    .border(1.dp, AmberGold.copy(alpha = 0.5f), RoundedCornerShape(10.dp))
                                    .testTag("guest_mode_info_card")
                            ) {
                                Text(
                                    text = "Guest Mode ready: fill your Driver & Company details on the right and start immediately without Google login.",
                                    style = MaterialTheme.typography.bodyMedium,
                                    color = AmberGold,
                                    modifier = Modifier.padding(10.dp)
                                )
                            }
                        }

                        if (state.errorMessage != null) {
                            Surface(
                                color = MaterialTheme.colorScheme.errorContainer,
                                shape = RoundedCornerShape(8.dp),
                                modifier = Modifier.fillMaxWidth()
                            ) {
                                Text(
                                    text = state.errorMessage,
                                    style = MaterialTheme.typography.bodyMedium,
                                    color = MaterialTheme.colorScheme.onErrorContainer,
                                    modifier = Modifier.padding(10.dp)
                                )
                            }
                        }
                    }
                }
            }

            Card(
                colors = CardDefaults.cardColors(containerColor = CharcoalPanel),
                shape = RoundedCornerShape(16.dp),
                modifier = Modifier
                    .weight(0.58f)
                    .fillMaxHeight()
                    .border(1.dp, SlateBorder, RoundedCornerShape(16.dp))
            ) {
                Column(
                    modifier = Modifier
                        .fillMaxSize()
                        .padding(16.dp)
                        .verticalScroll(rememberScrollState()),
                    verticalArrangement = Arrangement.spacedBy(12.dp)
                ) {
                    Text(
                        text = "COMPANY & DRIVER REGISTRATION",
                        style = MaterialTheme.typography.titleLarge,
                        color = AmberGold
                    )

                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(12.dp)
                    ) {
                        OutlinedTextField(
                            value = driverName,
                            onValueChange = { if (it.length <= 32) driverName = it },
                            label = { Text("Driver Name") },
                            placeholder = { Text("e.g. Alex Mercer") },
                            leadingIcon = {
                                Icon(Icons.Filled.AccountCircle, contentDescription = null, tint = SkyBlueAccent)
                            },
                            singleLine = true,
                            colors = OutlinedTextFieldDefaults.colors(
                                focusedBorderColor = AmberGold,
                                unfocusedBorderColor = SlateBorder,
                                focusedLabelColor = AmberGold
                            ),
                            modifier = Modifier
                                .weight(1f)
                                .testTag("driver_name_input")
                        )

                        OutlinedTextField(
                            value = companyName,
                            onValueChange = { if (it.length <= 40) companyName = it },
                            label = { Text("Company Name") },
                            placeholder = { Text("e.g. EuroFreight Logistics") },
                            leadingIcon = {
                                Icon(Icons.Filled.Business, contentDescription = null, tint = AmberGold)
                            },
                            singleLine = true,
                            colors = OutlinedTextFieldDefaults.colors(
                                focusedBorderColor = AmberGold,
                                unfocusedBorderColor = SlateBorder,
                                focusedLabelColor = AmberGold
                            ),
                            modifier = Modifier
                                .weight(1f)
                                .testTag("company_name_input")
                        )
                    }

                    Text(
                        text = "Company Emblem",
                        style = MaterialTheme.typography.titleMedium,
                        color = MaterialTheme.colorScheme.onSurface
                    )

                    FlowRow(
                        horizontalArrangement = Arrangement.spacedBy(8.dp),
                        verticalArrangement = Arrangement.spacedBy(8.dp)
                    ) {
                        CompanyEmblem.entries.forEach { emblem ->
                            val selected = emblem == selectedEmblem
                            Surface(
                                color = if (selected) AmberSoftContainer else ElevatedSlate,
                                shape = RoundedCornerShape(10.dp),
                                modifier = Modifier
                                    .heightIn(min = 48.dp)
                                    .clip(RoundedCornerShape(10.dp))
                                    .border(
                                        width = if (selected) 2.dp else 1.dp,
                                        color = if (selected) AmberGold else SlateBorder,
                                        shape = RoundedCornerShape(10.dp)
                                    )
                                    .clickable { selectedEmblemName = emblem.name }
                                    .testTag("emblem_${emblem.name.lowercase()}")
                            ) {
                                Row(
                                    modifier = Modifier.padding(horizontal = 12.dp, vertical = 10.dp),
                                    verticalAlignment = Alignment.CenterVertically,
                                    horizontalArrangement = Arrangement.spacedBy(8.dp)
                                ) {
                                    Icon(
                                        imageVector = emblemIcon(emblem),
                                        contentDescription = emblem.title,
                                        tint = if (selected) AmberGold else MaterialTheme.colorScheme.onSurfaceVariant,
                                        modifier = Modifier.size(18.dp)
                                    )
                                    Text(
                                        text = emblem.title,
                                        style = MaterialTheme.typography.bodyMedium,
                                        color = if (selected) AmberGold else MaterialTheme.colorScheme.onSurface
                                    )
                                }
                            }
                        }
                    }

                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceBetween,
                        verticalAlignment = Alignment.CenterVertically
                    ) {
                        Text(
                            text = "Select First European Headquarters City",
                            style = MaterialTheme.typography.titleMedium,
                            color = MaterialTheme.colorScheme.onSurface
                        )
                        Text(
                            text = "${selectedCity.name} (${selectedCity.country})",
                            style = MaterialTheme.typography.labelSmall,
                            color = SkyBlueAccent
                        )
                    }

                    FlowRow(
                        horizontalArrangement = Arrangement.spacedBy(8.dp),
                        verticalArrangement = Arrangement.spacedBy(8.dp)
                    ) {
                        PanEuropeanCatalog.starterCities.forEach { city ->
                            val isSelected = city.id == selectedCityId
                            Surface(
                                color = if (isSelected) SkyBlueContainer else ElevatedSlate,
                                shape = RoundedCornerShape(10.dp),
                                modifier = Modifier
                                    .heightIn(min = 48.dp)
                                    .clip(RoundedCornerShape(10.dp))
                                    .border(
                                        width = if (isSelected) 2.dp else 1.dp,
                                        color = if (isSelected) SkyBlueAccent else SlateBorder,
                                        shape = RoundedCornerShape(10.dp)
                                    )
                                    .clickable { selectedCityId = city.id }
                                    .testTag("starter_city_${city.id}")
                            ) {
                                Row(
                                    modifier = Modifier.padding(horizontal = 12.dp, vertical = 8.dp),
                                    verticalAlignment = Alignment.CenterVertically,
                                    horizontalArrangement = Arrangement.spacedBy(6.dp)
                                ) {
                                    Icon(
                                        imageVector = Icons.Filled.LocationCity,
                                        contentDescription = city.name,
                                        tint = if (isSelected) SkyBlueAccent else MaterialTheme.colorScheme.onSurfaceVariant,
                                        modifier = Modifier.size(16.dp)
                                    )
                                    Column {
                                        Text(
                                            text = city.name,
                                            style = MaterialTheme.typography.bodyMedium,
                                            fontWeight = FontWeight.SemiBold,
                                            color = if (isSelected) SkyBlueAccent else MaterialTheme.colorScheme.onSurface
                                        )
                                        Text(
                                            text = city.country,
                                            style = MaterialTheme.typography.labelSmall,
                                            color = MaterialTheme.colorScheme.onSurfaceVariant
                                        )
                                    }
                                }
                            }
                        }
                    }

                    Spacer(modifier = Modifier.height(4.dp))

                    val namesValid = driverName.trim().length >= 2 && companyName.trim().length >= 2
                    val canSubmit = !state.isBusy && namesValid

                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(10.dp)
                    ) {
                        Button(
                            onClick = {
                                onCreateCareer(driverName, companyName, selectedEmblem, selectedCityId, !state.isSignedIn)
                            },
                            enabled = canSubmit,
                            colors = ButtonDefaults.buttonColors(
                                containerColor = AmberGold,
                                contentColor = ObsidianSlate
                            ),
                            shape = RoundedCornerShape(12.dp),
                            modifier = Modifier
                                .weight(1f)
                                .heightIn(min = 54.dp)
                                .testTag("create_career_button")
                        ) {
                            if (state.isBusy) {
                                CircularProgressIndicator(
                                    color = ObsidianSlate,
                                    strokeWidth = 2.dp,
                                    modifier = Modifier.size(20.dp)
                                )
                                Spacer(modifier = Modifier.width(8.dp))
                            }
                            Text(
                                text = if (state.isSignedIn) {
                                    stringResource(id = R.string.action_create_company)
                                } else {
                                    stringResource(id = R.string.action_create_guest_company)
                                },
                                style = MaterialTheme.typography.labelLarge
                            )
                        }

                        if (!state.isSignedIn) {
                            OutlinedButton(
                                onClick = {
                                    if (namesValid) {
                                        onCreateCareer(driverName, companyName, selectedEmblem, selectedCityId, true)
                                    } else {
                                        onCreateCareer("Alex Mercer", "EuroFreight Guest", selectedEmblem, selectedCityId, true)
                                    }
                                },
                                enabled = !state.isBusy,
                                shape = RoundedCornerShape(12.dp),
                                modifier = Modifier
                                    .heightIn(min = 54.dp)
                                    .testTag("guest_mode_button")
                            ) {
                                Text(
                                    text = stringResource(id = R.string.action_continue_guest),
                                    style = MaterialTheme.typography.labelLarge,
                                    color = SkyBlueAccent
                                )
                            }
                        }
                    }
                }
            }
        }
    }
}

fun emblemIcon(emblem: CompanyEmblem): ImageVector = when (emblem) {
    CompanyEmblem.LION_GOLD -> Icons.Filled.Shield
    CompanyEmblem.EAGLE_BLUE -> Icons.Filled.Flight
    CompanyEmblem.CROWN_AMBER -> Icons.Filled.WorkspacePremium
    CompanyEmblem.ANCHOR_TEAL -> Icons.Filled.Anchor
    CompanyEmblem.COMPASS_RED -> Icons.Filled.Explore
}
