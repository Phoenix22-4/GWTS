package com.example.gwts.ui

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectTapGestures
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
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.filled.Logout
import androidx.compose.material.icons.filled.AccountCircle
import androidx.compose.material.icons.filled.Anchor
import androidx.compose.material.icons.filled.Cancel
import androidx.compose.material.icons.filled.CheckCircle
import androidx.compose.material.icons.filled.Close
import androidx.compose.material.icons.filled.CloudUpload
import androidx.compose.material.icons.filled.Dashboard
import androidx.compose.material.icons.filled.DirectionsBus
import androidx.compose.material.icons.filled.DirectionsCar
import androidx.compose.material.icons.filled.DirectionsRailway
import androidx.compose.material.icons.filled.Flight
import androidx.compose.material.icons.filled.FlightTakeoff
import androidx.compose.material.icons.filled.Gamepad
import androidx.compose.material.icons.filled.Garage
import androidx.compose.material.icons.filled.GpsFixed
import androidx.compose.material.icons.filled.LocalShipping
import androidx.compose.material.icons.filled.Map
import androidx.compose.material.icons.filled.NearMe
import androidx.compose.material.icons.filled.Sailing
import androidx.compose.material.icons.filled.Settings
import androidx.compose.material.icons.filled.Speed
import androidx.compose.material.icons.filled.TwoWheeler
import androidx.compose.material.icons.filled.WorkOutline
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.NavigationRail
import androidx.compose.material3.NavigationRailItem
import androidx.compose.material3.NavigationRailItemDefaults
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Slider
import androidx.compose.material3.SliderDefaults
import androidx.compose.material3.Surface
import androidx.compose.material3.Switch
import androidx.compose.material3.SwitchDefaults
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableDoubleStateOf
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.StrokeJoin
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.layout.onSizeChanged
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.res.painterResource
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.IntSize
import androidx.compose.ui.unit.dp
import com.example.R
import com.example.gwts.career.CareerJobRecord
import com.example.gwts.career.CompanyEmblem
import com.example.gwts.career.DriverCareerProfile
import com.example.gwts.career.FreightOffer
import com.example.gwts.career.PanEuropeanCatalog
import com.example.gwts.career.SteeringModeOption
import com.example.gwts.career.VehicleClassSpec
import java.text.NumberFormat
import java.util.Locale
import kotlin.math.hypot
import kotlin.math.min

@Composable
fun EtsHomeHubScreen(
    state: CareerUiState.Ready,
    onSelectTab: (HubTab) -> Unit,
    onSelectMapCity: (String) -> Unit,
    onRelocateToCity: (String) -> Unit,
    onSelectVehicle: (Int) -> Unit,
    onAcceptOffer: (FreightOffer) -> Unit,
    onCancelActiveJob: () -> Unit,
    onSaveSettings: (
        steerMode: SteeringModeOption,
        pedalSwapLeftRight: Boolean,
        invertYAxis: Boolean,
        steerSensitivity: Double,
        steerNonLinearity: Double,
        steerDeadzone: Double,
        autoCenterSpeed: Double,
        targetFpsMode: Int,
        cameraPassMode: Int
    ) -> Unit,
    onDriveClick: () -> Unit,
    onLinkGoogleClick: () -> Unit = {},
    onResolveGuestCloudChoice: (useGuestProgress: Boolean) -> Unit = {},
    onSignOutClick: () -> Unit,
    onDismissBanner: () -> Unit
) {
    val profile = state.profile
    val emblem = CompanyEmblem.safeParse(profile.companyEmblem)
    val vehicle = VehicleClassSpec.fromId(profile.activeVehicleClass)
    val currentCity = PanEuropeanCatalog.nearestCity(profile.worldX, profile.worldZ)
    val eurFormat = remember { NumberFormat.getIntegerInstance(Locale.GERMANY) }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .background(ObsidianSlate)
            .safeDrawingPadding()
            .padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        // 1. Top ETS2 Telemetry Header Bar
        Surface(
            color = CharcoalPanel,
            shape = RoundedCornerShape(14.dp),
            modifier = Modifier
                .fillMaxWidth()
                .border(1.dp, SlateBorder, RoundedCornerShape(14.dp))
        ) {
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .padding(horizontal = 14.dp, vertical = 10.dp),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.SpaceBetween
            ) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(10.dp),
                    modifier = Modifier.weight(1f)
                ) {
                    Surface(
                        color = AmberSoftContainer,
                        shape = RoundedCornerShape(10.dp),
                        modifier = Modifier
                            .size(44.dp)
                            .border(1.dp, AmberGold, RoundedCornerShape(10.dp))
                    ) {
                        Box(contentAlignment = Alignment.Center) {
                            Icon(
                                imageVector = emblemIcon(emblem),
                                contentDescription = emblem.title,
                                tint = AmberGold,
                                modifier = Modifier.size(24.dp)
                            )
                        }
                    }
                    Column {
                        Text(
                            text = profile.companyName,
                            style = MaterialTheme.typography.titleLarge,
                            color = MaterialTheme.colorScheme.onSurface,
                            maxLines = 1,
                            overflow = TextOverflow.Ellipsis
                        )
                        Text(
                            text = "${profile.driverName} • Lv.${profile.level} • ${currentCity.name}",
                            style = MaterialTheme.typography.labelSmall,
                            color = SkyBlueAccent,
                            maxLines = 1,
                            overflow = TextOverflow.Ellipsis
                        )
                    }
                }

                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(18.dp)
                ) {
                    HeaderStat("BANK BALANCE", "€${eurFormat.format(profile.bankEur)}", AmberGold)
                    HeaderStat("ODOMETER", String.format(Locale.US, "%.1f km", profile.odometerKm), SkyBlueAccent)
                    HeaderStat("ACTIVE BAY", vehicle.title, MaterialTheme.colorScheme.onSurface)

                    Button(
                        onClick = onDriveClick,
                        colors = ButtonDefaults.buttonColors(
                            containerColor = EmeraldDrive,
                            contentColor = ObsidianSlate
                        ),
                        shape = RoundedCornerShape(12.dp),
                        modifier = Modifier
                            .heightIn(min = 50.dp)
                            .testTag("hub_drive_button")
                    ) {
                        Icon(
                            imageVector = Icons.Filled.LocalShipping,
                            contentDescription = "Launch driving cockpit",
                            modifier = Modifier.size(20.dp)
                        )
                        Spacer(modifier = Modifier.width(8.dp))
                        Text(
                            text = stringResource(id = R.string.action_drive),
                            style = MaterialTheme.typography.labelLarge
                        )
                    }
                }
            }
        }

        if (state.isGuestMode) {
            Surface(
                color = AmberSoftContainer,
                shape = RoundedCornerShape(10.dp),
                modifier = Modifier
                    .fillMaxWidth()
                    .border(1.dp, AmberGold.copy(alpha = 0.65f), RoundedCornerShape(10.dp))
                    .testTag("guest_hub_banner")
            ) {
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .padding(horizontal = 14.dp, vertical = 8.dp),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.SpaceBetween
                ) {
                    Row(
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.spacedBy(8.dp),
                        modifier = Modifier.weight(1f)
                    ) {
                        Icon(
                            imageVector = Icons.Filled.CloudUpload,
                            contentDescription = "Guest career backup",
                            tint = AmberGold,
                            modifier = Modifier.size(18.dp)
                        )
                        Text(
                            text = "Guest Mode Active — Progress saved locally. Link Google anytime to keep your career across devices.",
                            style = MaterialTheme.typography.bodyMedium,
                            color = MaterialTheme.colorScheme.onSurface
                        )
                    }
                    Spacer(modifier = Modifier.width(10.dp))
                    Button(
                        onClick = onLinkGoogleClick,
                        enabled = !state.isSaving,
                        colors = ButtonDefaults.buttonColors(containerColor = SkyBlueAccent, contentColor = ObsidianSlate),
                        shape = RoundedCornerShape(8.dp),
                        modifier = Modifier
                            .heightIn(min = 48.dp)
                            .testTag("link_google_button")
                    ) {
                        Icon(
                            imageVector = Icons.Filled.AccountCircle,
                            contentDescription = "Link Google Account",
                            modifier = Modifier.size(18.dp)
                        )
                        Spacer(modifier = Modifier.width(6.dp))
                        Text(
                            text = stringResource(id = R.string.action_link_google),
                            style = MaterialTheme.typography.labelLarge
                        )
                    }
                }
            }
        }

        if (state.statusBanner != null) {
            Surface(
                color = SkyBlueContainer,
                shape = RoundedCornerShape(10.dp),
                modifier = Modifier
                    .fillMaxWidth()
                    .border(1.dp, SkyBlueAccent.copy(alpha = 0.6f), RoundedCornerShape(10.dp))
            ) {
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .padding(horizontal = 14.dp, vertical = 8.dp),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.SpaceBetween
                ) {
                    Text(
                        text = state.statusBanner,
                        style = MaterialTheme.typography.bodyMedium,
                        color = SkyBlueAccent,
                        modifier = Modifier.weight(1f)
                    )
                    IconButton(
                        onClick = onDismissBanner,
                        modifier = Modifier.size(48.dp)
                    ) {
                        Icon(Icons.Filled.Close, contentDescription = "Dismiss notification", tint = SkyBlueAccent)
                    }
                }
            }
        }

        // 2. Main ETS2 Cockpit Console: Left NavigationRail + Tab Body
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .weight(1f),
            horizontalArrangement = Arrangement.spacedBy(12.dp)
        ) {
            Surface(
                color = CharcoalPanel,
                shape = RoundedCornerShape(14.dp),
                modifier = Modifier
                    .fillMaxHeight()
                    .border(1.dp, SlateBorder, RoundedCornerShape(14.dp))
            ) {
                NavigationRail(
                    containerColor = Color.Transparent,
                    modifier = Modifier.padding(vertical = 6.dp)
                ) {
                    val items = listOf(
                        Triple(HubTab.OVERVIEW, "Hub", Icons.Filled.Dashboard),
                        Triple(HubTab.WORLD_MAP, "Map", Icons.Filled.Map),
                        Triple(HubTab.FREIGHT_MARKET, "Freight", Icons.Filled.WorkOutline),
                        Triple(HubTab.FLEET_GARAGE, "Fleet", Icons.Filled.Garage),
                        Triple(HubTab.CONTROLS, "Settings", Icons.Filled.Settings)
                    )
                    items.forEach { (tab, label, icon) ->
                        NavigationRailItem(
                            selected = state.selectedHubTab == tab,
                            onClick = { onSelectTab(tab) },
                            icon = { Icon(icon, contentDescription = label) },
                            label = { Text(label, style = MaterialTheme.typography.labelSmall) },
                            colors = NavigationRailItemDefaults.colors(
                                selectedIconColor = AmberGold,
                                selectedTextColor = AmberGold,
                                indicatorColor = AmberSoftContainer,
                                unselectedIconColor = MaterialTheme.colorScheme.onSurfaceVariant,
                                unselectedTextColor = MaterialTheme.colorScheme.onSurfaceVariant
                            ),
                            modifier = Modifier.testTag("nav_tab_${tab.name.lowercase()}")
                        )
                    }
                }
            }

            Box(modifier = Modifier.weight(1f).fillMaxHeight()) {
                when (state.selectedHubTab) {
                    HubTab.OVERVIEW -> OverviewTab(
                        state = state,
                        onDriveClick = onDriveClick,
                        onOpenFreight = { onSelectTab(HubTab.FREIGHT_MARKET) },
                        onOpenMap = { onSelectTab(HubTab.WORLD_MAP) },
                        onCancelActiveJob = onCancelActiveJob
                    )
                    HubTab.WORLD_MAP -> EuropeWorldMapTab(
                        profile = profile,
                        activeJob = state.activeJob,
                        selectedCityId = state.selectedMapCityId,
                        isSaving = state.isSaving,
                        onSelectCity = onSelectMapCity,
                        onRelocateToCity = onRelocateToCity,
                        onDriveNow = onDriveClick
                    )
                    HubTab.FREIGHT_MARKET -> FreightMarketTab(
                        state = state,
                        onAcceptOffer = onAcceptOffer
                    )
                    HubTab.FLEET_GARAGE -> FleetGarageTab(
                        activeVehicleId = profile.activeVehicleClass,
                        onSelectVehicle = onSelectVehicle,
                        onDriveClick = onDriveClick
                    )
                    HubTab.CONTROLS -> ControlsSettingsTab(
                        profile = profile,
                        isGuestMode = state.isGuestMode,
                        onSaveSettings = onSaveSettings,
                        onLinkGoogleClick = onLinkGoogleClick,
                        onSignOutClick = onSignOutClick
                    )
                }
            }
        }
    }

    if (state.pendingGuestCloudChoice) {
        AlertDialog(
            onDismissRequest = { onResolveGuestCloudChoice(false) },
            containerColor = CharcoalPanel,
            title = {
                Text(
                    text = "Existing Cloud Career Found",
                    style = MaterialTheme.typography.titleLarge,
                    color = AmberGold
                )
            },
            text = {
                Text(
                    text = "This Google account already has a saved GWTS career. Keep your existing Cloud Career or overwrite it with your current Guest Mode progress?",
                    style = MaterialTheme.typography.bodyMedium,
                    color = MaterialTheme.colorScheme.onSurface
                )
            },
            confirmButton = {
                Button(
                    onClick = { onResolveGuestCloudChoice(true) },
                    colors = ButtonDefaults.buttonColors(containerColor = AmberGold, contentColor = ObsidianSlate),
                    modifier = Modifier.testTag("dialog_use_guest_button")
                ) {
                    Text("Use Guest Progress")
                }
            },
            dismissButton = {
                TextButton(
                    onClick = { onResolveGuestCloudChoice(false) },
                    modifier = Modifier.testTag("dialog_keep_cloud_button")
                ) {
                    Text("Keep Cloud Career", color = SkyBlueAccent)
                }
            }
        )
    }
}

@Composable
private fun HeaderStat(label: String, value: String, valueColor: Color) {
    Column(horizontalAlignment = Alignment.End) {
        Text(
            text = label,
            style = MaterialTheme.typography.labelSmall,
            color = MaterialTheme.colorScheme.onSurfaceVariant
        )
        Text(
            text = value,
            style = MaterialTheme.typography.titleMedium,
            fontWeight = FontWeight.Bold,
            color = valueColor
        )
    }
}

@Composable
private fun OverviewTab(
    state: CareerUiState.Ready,
    onDriveClick: () -> Unit,
    onOpenFreight: () -> Unit,
    onOpenMap: () -> Unit,
    onCancelActiveJob: () -> Unit
) {
    val p = state.profile
    val vehicle = VehicleClassSpec.fromId(p.activeVehicleClass)
    val city = PanEuropeanCatalog.nearestCity(p.worldX, p.worldZ)
    val steerMode = SteeringModeOption.safeParse(p.steerMode)

    Row(
        modifier = Modifier.fillMaxSize(),
        horizontalArrangement = Arrangement.spacedBy(12.dp)
    ) {
        // Left: Active Truck / Vehicle Garage Showcase + Live World State
        Card(
            colors = CardDefaults.cardColors(containerColor = CharcoalPanel),
            shape = RoundedCornerShape(14.dp),
            modifier = Modifier
                .weight(0.58f)
                .fillMaxHeight()
                .border(1.dp, SlateBorder, RoundedCornerShape(14.dp))
        ) {
            Column(modifier = Modifier.fillMaxSize()) {
                Box(
                    modifier = Modifier
                        .fillMaxWidth()
                        .weight(0.54f)
                ) {
                    Image(
                        painter = painterResource(id = R.drawable.img_splash_transit_1796370431609),
                        contentDescription = "Active fleet showcase",
                        contentScale = ContentScale.Crop,
                        modifier = Modifier.fillMaxSize()
                    )
                    Box(
                        modifier = Modifier
                            .fillMaxSize()
                            .background(
                                Brush.verticalGradient(
                                    listOf(Color.Transparent, CharcoalPanel.copy(alpha = 0.95f))
                                )
                            )
                    )
                    Column(
                        modifier = Modifier
                            .align(Alignment.BottomStart)
                            .padding(16.dp)
                    ) {
                        Surface(
                            color = AmberSoftContainer,
                            shape = RoundedCornerShape(6.dp),
                            modifier = Modifier.border(1.dp, AmberGold, RoundedCornerShape(6.dp))
                        ) {
                            Text(
                                text = vehicle.category.uppercase(),
                                style = MaterialTheme.typography.labelSmall,
                                color = AmberGold,
                                modifier = Modifier.padding(horizontal = 8.dp, vertical = 3.dp)
                            )
                        }
                        Spacer(modifier = Modifier.height(4.dp))
                        Text(
                            text = vehicle.title,
                            style = MaterialTheme.typography.headlineMedium,
                            color = MaterialTheme.colorScheme.onSurface
                        )
                        Text(
                            text = "${vehicle.subtitle} • Top Speed ${vehicle.maxSpeedKmh} km/h",
                            style = MaterialTheme.typography.bodyMedium,
                            color = MaterialTheme.colorScheme.onSurfaceVariant
                        )
                    }
                }

                Column(
                    modifier = Modifier
                        .weight(0.46f)
                        .padding(14.dp),
                    verticalArrangement = Arrangement.spacedBy(10.dp)
                ) {
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceBetween
                    ) {
                        Text("FUEL RESERVE", style = MaterialTheme.typography.labelSmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
                        Text("${(p.fuelRatio * 100).toInt()}%", style = MaterialTheme.typography.labelSmall, color = AmberGold)
                    }
                    LinearProgressIndicator(
                        progress = { p.fuelRatio.toFloat().coerceIn(0f, 1f) },
                        color = AmberGold,
                        trackColor = ElevatedSlate,
                        modifier = Modifier
                            .fillMaxWidth()
                            .height(8.dp)
                            .clip(RoundedCornerShape(4.dp))
                    )

                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(10.dp)
                    ) {
                        InfoPill("PARKED LOCATION", "${city.name} (${city.country})", Modifier.weight(1f))
                        InfoPill("STEERING INPUT", steerMode.displayLabel, Modifier.weight(1f))
                    }

                    Button(
                        onClick = onDriveClick,
                        colors = ButtonDefaults.buttonColors(containerColor = EmeraldDrive, contentColor = ObsidianSlate),
                        shape = RoundedCornerShape(10.dp),
                        modifier = Modifier
                            .fillMaxWidth()
                            .heightIn(min = 50.dp)
                            .testTag("overview_drive_button")
                    ) {
                        Text("CONTINUE REAL-LIFE CAREER IN ${city.name.uppercase()}", style = MaterialTheme.typography.labelLarge)
                    }
                }
            }
        }

        // Right: Active Contract Advisor & Recent Deliveries
        Card(
            colors = CardDefaults.cardColors(containerColor = CharcoalPanel),
            shape = RoundedCornerShape(14.dp),
            modifier = Modifier
                .weight(0.42f)
                .fillMaxHeight()
                .border(1.dp, SlateBorder, RoundedCornerShape(14.dp))
        ) {
            Column(
                modifier = Modifier
                    .fillMaxSize()
                    .padding(14.dp)
                    .verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(10.dp)
            ) {
                Text(
                    text = "DISPATCH & ACTIVE CONTRACT",
                    style = MaterialTheme.typography.titleLarge,
                    color = AmberGold
                )

                val job = state.activeJob
                if (job != null) {
                    val dest = PanEuropeanCatalog.cityById(job.destinationCityId)
                    val orig = PanEuropeanCatalog.cityById(job.originCityId)
                    Surface(
                        color = ElevatedSlate,
                        shape = RoundedCornerShape(12.dp),
                        modifier = Modifier
                            .fillMaxWidth()
                            .border(1.dp, EmeraldDrive.copy(alpha = 0.6f), RoundedCornerShape(12.dp))
                    ) {
                        Column(
                            modifier = Modifier.padding(12.dp),
                            verticalArrangement = Arrangement.spacedBy(6.dp)
                        ) {
                            Text(
                                text = job.cargoTitle,
                                style = MaterialTheme.typography.titleMedium,
                                color = MaterialTheme.colorScheme.onSurface
                            )
                            Text(
                                text = "${orig.name} -> ${dest.name} (${job.distanceKm} km)",
                                style = MaterialTheme.typography.labelSmall,
                                color = SkyBlueAccent
                            )
                            Text(
                                text = "Reward: €${job.payoutEur} • Arrive within 1.2 km of ${dest.name}",
                                style = MaterialTheme.typography.bodyMedium,
                                color = EmeraldDrive
                            )
                            Spacer(modifier = Modifier.height(4.dp))
                            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                                Button(
                                    onClick = onDriveClick,
                                    colors = ButtonDefaults.buttonColors(containerColor = AmberGold, contentColor = ObsidianSlate),
                                    modifier = Modifier.weight(1f).heightIn(min = 48.dp)
                                ) {
                                    Text("Haul Now", style = MaterialTheme.typography.labelLarge)
                                }
                                OutlinedButton(
                                    onClick = onCancelActiveJob,
                                    modifier = Modifier.heightIn(min = 48.dp)
                                ) {
                                    Icon(Icons.Filled.Cancel, contentDescription = "Cancel active job", modifier = Modifier.size(18.dp))
                                }
                            }
                        }
                    }
                } else {
                    Surface(
                        color = ElevatedSlate,
                        shape = RoundedCornerShape(12.dp),
                        modifier = Modifier
                            .fillMaxWidth()
                            .border(1.dp, SlateBorder, RoundedCornerShape(12.dp))
                    ) {
                        Column(
                            modifier = Modifier.padding(14.dp),
                            verticalArrangement = Arrangement.spacedBy(8.dp)
                        ) {
                            Text(
                                text = "Free Roam / No Active Contract",
                                style = MaterialTheme.typography.titleMedium,
                                color = MaterialTheme.colorScheme.onSurface
                            )
                            Text(
                                text = "Explore Europe freely from Portugal & UK to Russia & Turkey, or accept a Freight Market delivery to earn € and XP.",
                                style = MaterialTheme.typography.bodyMedium,
                                color = MaterialTheme.colorScheme.onSurfaceVariant
                            )
                            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                                Button(
                                    onClick = onOpenFreight,
                                    colors = ButtonDefaults.buttonColors(containerColor = AmberGold, contentColor = ObsidianSlate),
                                    modifier = Modifier.weight(1f).heightIn(min = 48.dp)
                                ) {
                                    Text("Freight Market", style = MaterialTheme.typography.labelLarge)
                                }
                                OutlinedButton(
                                    onClick = onOpenMap,
                                    modifier = Modifier.weight(1f).heightIn(min = 48.dp)
                                ) {
                                    Text("Europe Map", style = MaterialTheme.typography.labelLarge)
                                }
                            }
                        }
                    }
                }

                HorizontalDivider(color = SlateBorder)

                Text(
                    text = "RECENT CAREER LOG",
                    style = MaterialTheme.typography.labelSmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant
                )

                val past = state.jobHistory.take(4)
                if (past.isEmpty()) {
                    Text(
                        text = "No completed contracts yet. Sign your first delivery from the Freight Market.",
                        style = MaterialTheme.typography.bodyMedium,
                        color = MaterialTheme.colorScheme.onSurfaceVariant
                    )
                } else {
                    past.forEach { rec ->
                        val oName = PanEuropeanCatalog.cityById(rec.originCityId).name
                        val dName = PanEuropeanCatalog.cityById(rec.destinationCityId).name
                        Surface(
                            color = ElevatedSlate,
                            shape = RoundedCornerShape(8.dp),
                            modifier = Modifier.fillMaxWidth()
                        ) {
                            Row(
                                modifier = Modifier.padding(10.dp),
                                horizontalArrangement = Arrangement.SpaceBetween,
                                verticalAlignment = Alignment.CenterVertically
                            ) {
                                Column(modifier = Modifier.weight(1f)) {
                                    Text(rec.cargoTitle, style = MaterialTheme.typography.bodyMedium, maxLines = 1, overflow = TextOverflow.Ellipsis)
                                    Text("$oName -> $dName (${rec.status.uppercase()})", style = MaterialTheme.typography.labelSmall, color = SkyBlueAccent)
                                }
                                Text("€${rec.payoutEur}", style = MaterialTheme.typography.labelSmall, color = AmberGold)
                            }
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun InfoPill(label: String, value: String, modifier: Modifier = Modifier) {
    Surface(
        color = ElevatedSlate,
        shape = RoundedCornerShape(10.dp),
        modifier = modifier.border(1.dp, SlateBorder, RoundedCornerShape(10.dp))
    ) {
        Column(modifier = Modifier.padding(horizontal = 10.dp, vertical = 8.dp)) {
            Text(label, style = MaterialTheme.typography.labelSmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
            Text(value, style = MaterialTheme.typography.bodyMedium, fontWeight = FontWeight.SemiBold, maxLines = 1, overflow = TextOverflow.Ellipsis)
        }
    }
}

@Composable
private fun FreightMarketTab(
    state: CareerUiState.Ready,
    onAcceptOffer: (FreightOffer) -> Unit
) {
    LazyColumn(
        modifier = Modifier.fillMaxSize(),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        item {
            Text(
                text = "PAN-EUROPEAN FREIGHT & TRANSIT CONTRACTS",
                style = MaterialTheme.typography.titleLarge,
                color = AmberGold
            )
        }
        items(state.freightBoard, key = { it.offerId }) { offer ->
            val orig = PanEuropeanCatalog.cityById(offer.originCityId)
            val dest = PanEuropeanCatalog.cityById(offer.destinationCityId)
            val reqVeh = VehicleClassSpec.fromId(offer.requiredVehicleClass)
            Surface(
                color = CharcoalPanel,
                shape = RoundedCornerShape(12.dp),
                modifier = Modifier
                    .fillMaxWidth()
                    .border(1.dp, SlateBorder, RoundedCornerShape(12.dp))
            ) {
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .padding(14.dp),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.SpaceBetween
                ) {
                    Row(
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.spacedBy(12.dp),
                        modifier = Modifier.weight(1f)
                    ) {
                        Icon(
                            imageVector = vehicleIcon(reqVeh),
                            contentDescription = reqVeh.title,
                            tint = SkyBlueAccent,
                            modifier = Modifier.size(30.dp)
                        )
                        Column {
                            Text(offer.cargoTitle, style = MaterialTheme.typography.titleMedium)
                            Text(
                                text = "${orig.name} -> ${dest.name} • ${offer.distanceKm} km • ${reqVeh.title}",
                                style = MaterialTheme.typography.labelSmall,
                                color = SkyBlueAccent
                            )
                            Text(
                                text = "${offer.deadlineLabel} • +${offer.xpReward} XP",
                                style = MaterialTheme.typography.bodyMedium,
                                color = MaterialTheme.colorScheme.onSurfaceVariant
                            )
                        }
                    }

                    Row(
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.spacedBy(12.dp)
                    ) {
                        Text(
                            text = "€${offer.payoutEur}",
                            style = MaterialTheme.typography.headlineMedium,
                            color = AmberGold
                        )
                        Button(
                            onClick = { onAcceptOffer(offer) },
                            enabled = state.activeJob == null && !state.isSaving,
                            colors = ButtonDefaults.buttonColors(containerColor = AmberGold, contentColor = ObsidianSlate),
                            shape = RoundedCornerShape(10.dp),
                            modifier = Modifier
                                .heightIn(min = 48.dp)
                                .testTag("accept_job_${offer.offerId}")
                        ) {
                            Text(if (state.activeJob == null) "Accept Job" else "Busy", style = MaterialTheme.typography.labelLarge)
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun FleetGarageTab(
    activeVehicleId: Int,
    onSelectVehicle: (Int) -> Unit,
    onDriveClick: () -> Unit
) {
    LazyColumn(
        modifier = Modifier.fillMaxSize(),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        item {
            Text(
                text = "MULTI-MODAL FLEET GARAGE (9 DRIVABLE CLASSES)",
                style = MaterialTheme.typography.titleLarge,
                color = AmberGold
            )
        }
        items(VehicleClassSpec.entries, key = { it.id }) { spec ->
            val isActive = spec.id == activeVehicleId
            Surface(
                color = if (isActive) AmberSoftContainer else CharcoalPanel,
                shape = RoundedCornerShape(12.dp),
                modifier = Modifier
                    .fillMaxWidth()
                    .border(1.dp, if (isActive) AmberGold else SlateBorder, RoundedCornerShape(12.dp))
            ) {
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .padding(14.dp),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.SpaceBetween
                ) {
                    Row(
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.spacedBy(12.dp),
                        modifier = Modifier.weight(1f)
                    ) {
                        Icon(
                            imageVector = vehicleIcon(spec),
                            contentDescription = spec.title,
                            tint = if (isActive) AmberGold else SkyBlueAccent,
                            modifier = Modifier.size(32.dp)
                        )
                        Column {
                            Text(spec.title, style = MaterialTheme.typography.titleMedium)
                            Text(spec.subtitle, style = MaterialTheme.typography.bodyMedium, color = MaterialTheme.colorScheme.onSurfaceVariant)
                            Text("${spec.category} • Vmax ${spec.maxSpeedKmh} km/h", style = MaterialTheme.typography.labelSmall, color = SkyBlueAccent)
                        }
                    }
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        Button(
                            onClick = { onSelectVehicle(spec.id) },
                            colors = ButtonDefaults.buttonColors(
                                containerColor = if (isActive) EmeraldDrive else ElevatedSlate,
                                contentColor = if (isActive) ObsidianSlate else MaterialTheme.colorScheme.onSurface
                            ),
                            modifier = Modifier
                                .heightIn(min = 48.dp)
                                .testTag("select_vehicle_${spec.id}")
                        ) {
                            if (isActive) {
                                Icon(Icons.Filled.CheckCircle, contentDescription = "Selected", modifier = Modifier.size(18.dp))
                                Spacer(modifier = Modifier.width(6.dp))
                                Text("Deployed")
                            } else {
                                Text("Deploy")
                            }
                        }
                        if (isActive) {
                            Button(
                                onClick = onDriveClick,
                                colors = ButtonDefaults.buttonColors(containerColor = AmberGold, contentColor = ObsidianSlate),
                                modifier = Modifier.heightIn(min = 48.dp)
                            ) {
                                Text("DRIVE")
                            }
                        }
                    }
                }
            }
        }
    }
}

@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun ControlsSettingsTab(
    profile: DriverCareerProfile,
    isGuestMode: Boolean,
    onSaveSettings: (
        steerMode: SteeringModeOption,
        pedalSwapLeftRight: Boolean,
        invertYAxis: Boolean,
        steerSensitivity: Double,
        steerNonLinearity: Double,
        steerDeadzone: Double,
        autoCenterSpeed: Double,
        targetFpsMode: Int,
        cameraPassMode: Int
    ) -> Unit,
    onLinkGoogleClick: () -> Unit,
    onSignOutClick: () -> Unit
) {
    var steerMode by remember(profile.steerMode) { mutableStateOf(SteeringModeOption.safeParse(profile.steerMode)) }
    var pedalSwap by remember(profile.pedalSwapLeftRight) { mutableStateOf(profile.pedalSwapLeftRight) }
    var invertY by remember(profile.invertYAxis) { mutableStateOf(profile.invertYAxis) }
    var sensitivity by remember(profile.steerSensitivity) { mutableDoubleStateOf(profile.steerSensitivity) }
    var nonLinearity by remember(profile.steerNonLinearity) { mutableDoubleStateOf(profile.steerNonLinearity) }
    var deadzone by remember(profile.steerDeadzone) { mutableDoubleStateOf(profile.steerDeadzone) }
    var autoCenter by remember(profile.autoCenterSpeed) { mutableDoubleStateOf(profile.autoCenterSpeed) }
    var fpsMode by remember(profile.targetFpsMode) { mutableIntStateOf(profile.targetFpsMode) }
    var camMode by remember(profile.cameraPassMode) { mutableIntStateOf(profile.cameraPassMode) }

    Card(
        colors = CardDefaults.cardColors(containerColor = CharcoalPanel),
        shape = RoundedCornerShape(14.dp),
        modifier = Modifier
            .fillMaxSize()
            .border(1.dp, SlateBorder, RoundedCornerShape(14.dp))
    ) {
        Column(
            modifier = Modifier
                .fillMaxSize()
                .padding(16.dp)
                .verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(12.dp)
        ) {
            Text("STEERING, PEDALS & ENGINE SETTINGS", style = MaterialTheme.typography.titleLarge, color = AmberGold)

            Text("Steering Input Method", style = MaterialTheme.typography.titleMedium)
            FlowRow(
                horizontalArrangement = Arrangement.spacedBy(10.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp)
            ) {
                SteeringModeOption.entries.forEach { option ->
                    val selected = option == steerMode
                    Surface(
                        color = if (selected) AmberSoftContainer else ElevatedSlate,
                        shape = RoundedCornerShape(10.dp),
                        modifier = Modifier
                            .heightIn(min = 48.dp)
                            .clip(RoundedCornerShape(10.dp))
                            .border(if (selected) 2.dp else 1.dp, if (selected) AmberGold else SlateBorder, RoundedCornerShape(10.dp))
                            .clickable { steerMode = option }
                            .testTag("settings_steer_${option.name.lowercase()}")
                    ) {
                        Row(
                            modifier = Modifier.padding(horizontal = 14.dp, vertical = 12.dp),
                            verticalAlignment = Alignment.CenterVertically,
                            horizontalArrangement = Arrangement.spacedBy(8.dp)
                        ) {
                            Icon(Icons.Filled.Gamepad, contentDescription = null, tint = if (selected) AmberGold else SkyBlueAccent, modifier = Modifier.size(18.dp))
                            Text(option.displayLabel, color = if (selected) AmberGold else MaterialTheme.colorScheme.onSurface)
                        }
                    }
                }
            }

            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(16.dp)
            ) {
                ToggleCard(
                    label = "Swap Pedals (Left/Right)",
                    checked = pedalSwap,
                    onCheckedChange = { pedalSwap = it },
                    modifier = Modifier.weight(1f).testTag("settings_swap_pedals")
                )
                ToggleCard(
                    label = "Invert Y-Axis (Flight / Cam)",
                    checked = invertY,
                    onCheckedChange = { invertY = it },
                    modifier = Modifier.weight(1f).testTag("settings_invert_y")
                )
            }

            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(16.dp)
            ) {
                TuningSlider("Sensitivity", sensitivity, 0.25f..2.5f, { sensitivity = it }, Modifier.weight(1f))
                TuningSlider("Non-Linearity", nonLinearity, 0.0f..1.0f, { nonLinearity = it }, Modifier.weight(1f))
            }
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(16.dp)
            ) {
                TuningSlider("Deadzone", deadzone, 0.0f..0.25f, { deadzone = it }, Modifier.weight(1f))
                TuningSlider("Auto-Center", autoCenter, 0.5f..3.0f, { autoCenter = it }, Modifier.weight(1f))
            }

            Text("Target Frame Pacing", style = MaterialTheme.typography.titleMedium)
            Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                listOf(0 to "30 FPS", 1 to "60 FPS", 2 to "120 FPS").forEach { (idx, label) ->
                    val sel = fpsMode == idx
                    Surface(
                        color = if (sel) SkyBlueContainer else ElevatedSlate,
                        shape = RoundedCornerShape(10.dp),
                        modifier = Modifier
                            .heightIn(min = 48.dp)
                            .clip(RoundedCornerShape(10.dp))
                            .border(1.dp, if (sel) SkyBlueAccent else SlateBorder, RoundedCornerShape(10.dp))
                            .clickable { fpsMode = idx }
                            .testTag("settings_fps_$idx")
                    ) {
                        Row(
                            modifier = Modifier.padding(horizontal = 14.dp, vertical = 12.dp),
                            verticalAlignment = Alignment.CenterVertically,
                            horizontalArrangement = Arrangement.spacedBy(6.dp)
                        ) {
                            Icon(Icons.Filled.Speed, contentDescription = null, tint = SkyBlueAccent, modifier = Modifier.size(16.dp))
                            Text(label, color = if (sel) SkyBlueAccent else MaterialTheme.colorScheme.onSurface)
                        }
                    }
                }
            }

            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(10.dp),
                verticalAlignment = Alignment.CenterVertically
            ) {
                Button(
                    onClick = {
                        onSaveSettings(steerMode, pedalSwap, invertY, sensitivity, nonLinearity, deadzone, autoCenter, fpsMode, camMode)
                    },
                    colors = ButtonDefaults.buttonColors(containerColor = AmberGold, contentColor = ObsidianSlate),
                    modifier = Modifier
                        .heightIn(min = 50.dp)
                        .testTag("settings_save_button")
                ) {
                    Text(
                        text = if (isGuestMode) "Save Controls Locally" else "Save Controls to Cloud Career",
                        style = MaterialTheme.typography.labelLarge
                    )
                }

                if (isGuestMode) {
                    Button(
                        onClick = onLinkGoogleClick,
                        colors = ButtonDefaults.buttonColors(containerColor = SkyBlueAccent, contentColor = ObsidianSlate),
                        modifier = Modifier
                            .heightIn(min = 50.dp)
                            .testTag("settings_link_google_button")
                    ) {
                        Text(stringResource(id = R.string.action_link_google), style = MaterialTheme.typography.labelLarge)
                    }
                }

                Spacer(modifier = Modifier.weight(1f))

                OutlinedButton(
                    onClick = onSignOutClick,
                    modifier = Modifier
                        .heightIn(min = 50.dp)
                        .testTag("settings_signout_button")
                ) {
                    Icon(Icons.AutoMirrored.Filled.Logout, contentDescription = "Sign Out", tint = MaterialTheme.colorScheme.error, modifier = Modifier.size(18.dp))
                    Spacer(modifier = Modifier.width(6.dp))
                    Text(
                        text = stringResource(id = if (isGuestMode) R.string.action_end_guest else R.string.action_sign_out),
                        color = MaterialTheme.colorScheme.error
                    )
                }
            }
        }
    }
}

@Composable
private fun ToggleCard(
    label: String,
    checked: Boolean,
    onCheckedChange: (Boolean) -> Unit,
    modifier: Modifier = Modifier
) {
    Surface(
        color = ElevatedSlate,
        shape = RoundedCornerShape(10.dp),
        modifier = modifier.border(1.dp, SlateBorder, RoundedCornerShape(10.dp))
    ) {
        Row(
            modifier = Modifier.padding(horizontal = 12.dp, vertical = 8.dp),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.SpaceBetween
        ) {
            Text(label, style = MaterialTheme.typography.bodyMedium, modifier = Modifier.weight(1f))
            Switch(
                checked = checked,
                onCheckedChange = onCheckedChange,
                colors = SwitchDefaults.colors(checkedThumbColor = ObsidianSlate, checkedTrackColor = AmberGold)
            )
        }
    }
}

@Composable
private fun TuningSlider(
    label: String,
    value: Double,
    range: ClosedFloatingPointRange<Float>,
    onValueChange: (Double) -> Unit,
    modifier: Modifier = Modifier
) {
    Column(modifier = modifier) {
        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text(label, style = MaterialTheme.typography.bodyMedium)
            Text(String.format(Locale.US, "%.2f", value), style = MaterialTheme.typography.labelSmall, color = AmberGold)
        }
        Slider(
            value = value.toFloat().coerceIn(range),
            onValueChange = { onValueChange(it.toDouble()) },
            valueRange = range,
            colors = SliderDefaults.colors(thumbColor = AmberGold, activeTrackColor = AmberGold)
        )
    }
}

fun vehicleIcon(spec: VehicleClassSpec): ImageVector = when (spec) {
    VehicleClassSpec.SEMI_TRUCK -> Icons.Filled.LocalShipping
    VehicleClassSpec.DELIVERY_VAN -> Icons.Filled.LocalShipping
    VehicleClassSpec.MINIVAN -> Icons.Filled.DirectionsCar
    VehicleClassSpec.SEDAN -> Icons.Filled.DirectionsCar
    VehicleClassSpec.CITY_BUS -> Icons.Filled.DirectionsBus
    VehicleClassSpec.MOTORCYCLE -> Icons.Filled.TwoWheeler
    VehicleClassSpec.FREIGHT_TRAIN -> Icons.Filled.DirectionsRailway
    VehicleClassSpec.FERRY_SHIP -> Icons.Filled.Sailing
    VehicleClassSpec.REGIONAL_PLANE -> Icons.Filled.Flight
}

@OptIn(ExperimentalLayoutApi::class)
@Composable
fun EuropeWorldMapTab(
    profile: DriverCareerProfile,
    activeJob: CareerJobRecord?,
    selectedCityId: String,
    isSaving: Boolean,
    onSelectCity: (String) -> Unit,
    onRelocateToCity: (String) -> Unit,
    onDriveNow: () -> Unit
) {
    val selectedCity = PanEuropeanCatalog.cityById(selectedCityId)
    val distFromTruckKm = hypot(
        selectedCity.worldX - profile.worldX,
        selectedCity.worldZ - profile.worldZ
    ) / 1000.0
    var canvasSize by remember { mutableStateOf(IntSize(1, 1)) }

    val seaColor = SkyBlueContainer
    val landColor = ElevatedSlate
    val landStrokeColor = SlateBorder
    val motorwayColor = AmberGold
    val railColor = SkyBlueAccent
    val playerMarkerColor = EmeraldDrive
    val selectedRingColor = Color.White

    Row(
        modifier = Modifier.fillMaxSize(),
        horizontalArrangement = Arrangement.spacedBy(12.dp)
    ) {
        Card(
            colors = CardDefaults.cardColors(containerColor = CharcoalPanel),
            shape = RoundedCornerShape(14.dp),
            modifier = Modifier
                .weight(0.65f)
                .fillMaxHeight()
                .border(1.dp, SlateBorder, RoundedCornerShape(14.dp))
        ) {
            Box(modifier = Modifier.fillMaxSize()) {
                Canvas(
                    modifier = Modifier
                        .fillMaxSize()
                        .onSizeChanged { canvasSize = it }
                        .pointerInput(Unit) {
                            detectTapGestures { tap ->
                                val w = canvasSize.width.toFloat().coerceAtLeast(1f)
                                val h = canvasSize.height.toFloat().coerceAtLeast(1f)
                                val pad = 28f
                                val drawSize = min(w, h) - pad * 2f
                                val offX = (w - drawSize) * 0.5f
                                val offY = (h - drawSize) * 0.5f
                                val halfWorld = PanEuropeanCatalog.WORLD_HALF_EXTENT_M
                                val hitCity = PanEuropeanCatalog.cities.minByOrNull { city ->
                                    val sx = offX + ((city.worldX + halfWorld) / (2.0 * halfWorld)).toFloat() * drawSize
                                    val sy = offY + ((city.worldZ + halfWorld) / (2.0 * halfWorld)).toFloat() * drawSize
                                    hypot((tap.x - sx).toDouble(), (tap.y - sy).toDouble())
                                }
                                if (hitCity != null) {
                                    val sx = offX + ((hitCity.worldX + halfWorld) / (2.0 * halfWorld)).toFloat() * drawSize
                                    val sy = offY + ((hitCity.worldZ + halfWorld) / (2.0 * halfWorld)).toFloat() * drawSize
                                    if (hypot((tap.x - sx).toDouble(), (tap.y - sy).toDouble()) < 68.0) {
                                        onSelectCity(hitCity.id)
                                    }
                                }
                            }
                        }
                        .testTag("europe_map_canvas")
                ) {
                    val pad = 28f
                    val drawSize = min(size.width, size.height) - pad * 2f
                    val offX = (size.width - drawSize) * 0.5f
                    val offY = (size.height - drawSize) * 0.5f
                    val half = PanEuropeanCatalog.WORLD_HALF_EXTENT_M

                    fun toScreen(wx: Double, wz: Double): Offset = Offset(
                        x = offX + ((wx + half) / (2.0 * half)).toFloat() * drawSize,
                        y = offY + ((wz + half) / (2.0 * half)).toFloat() * drawSize
                    )

                    drawRect(color = seaColor, size = size)

                    for (g in -15000..15000 step 5000) {
                        val a = toScreen(-half, g.toDouble())
                        val b = toScreen(half, g.toDouble())
                        drawLine(landStrokeColor.copy(alpha = 0.25f), a, b, strokeWidth = 1f)
                        val c = toScreen(g.toDouble(), -half)
                        val d = toScreen(g.toDouble(), half)
                        drawLine(landStrokeColor.copy(alpha = 0.25f), c, d, strokeWidth = 1f)
                    }

                    listOf(
                        PanEuropeanCatalog.mainlandPolygonXZ,
                        PanEuropeanCatalog.britishIslesPolygonXZ,
                        PanEuropeanCatalog.scandinaviaPolygonXZ
                    ).forEach { poly ->
                        val p = Path()
                        poly.forEachIndexed { idx, (wx, wz) ->
                            val pt = toScreen(wx, wz)
                            if (idx == 0) p.moveTo(pt.x, pt.y) else p.lineTo(pt.x, pt.y)
                        }
                        p.close()
                        drawPath(p, color = landColor)
                        drawPath(p, color = landStrokeColor, style = Stroke(width = 2.2f))
                    }

                    val dashEffect = PathEffect.dashPathEffect(floatArrayOf(10f, 7f), 0f)
                    PanEuropeanCatalog.mapRoutes.forEach { route ->
                        val path = Path()
                        route.pointsXZ.forEachIndexed { idx, (wx, wz) ->
                            val pt = toScreen(wx, wz)
                            if (idx == 0) path.moveTo(pt.x, pt.y) else path.lineTo(pt.x, pt.y)
                        }
                        if (route.isRail) {
                            drawPath(
                                path = path,
                                color = railColor.copy(alpha = 0.55f),
                                style = Stroke(
                                    width = 2.4f,
                                    pathEffect = dashEffect,
                                    cap = StrokeCap.Round,
                                    join = StrokeJoin.Round
                                )
                            )
                        } else {
                            drawPath(
                                path = path,
                                color = motorwayColor.copy(alpha = 0.85f),
                                style = Stroke(
                                    width = 4.2f,
                                    cap = StrokeCap.Round,
                                    join = StrokeJoin.Round
                                )
                            )
                        }
                    }

                    if (activeJob != null) {
                        val orig = PanEuropeanCatalog.cityById(activeJob.originCityId)
                        val dest = PanEuropeanCatalog.cityById(activeJob.destinationCityId)
                        drawLine(
                            color = playerMarkerColor,
                            start = toScreen(profile.worldX, profile.worldZ),
                            end = toScreen(dest.worldX, dest.worldZ),
                            strokeWidth = 4.5f,
                            pathEffect = PathEffect.dashPathEffect(floatArrayOf(14f, 8f), 0f)
                        )
                        drawCircle(
                            color = playerMarkerColor.copy(alpha = 0.25f),
                            radius = 18f,
                            center = toScreen(orig.worldX, orig.worldZ)
                        )
                    }

                    PanEuropeanCatalog.cities.forEach { city ->
                        val pt = toScreen(city.worldX, city.worldZ)
                        val isSel = city.id == selectedCityId
                        val isHome = city.id == profile.homeCityId
                        val radius = if (isSel) 9.5f else 6.5f
                        drawCircle(
                            color = when {
                                isSel -> selectedRingColor
                                isHome -> AmberGold
                                city.hasPort || city.hasAirport -> railColor
                                else -> motorwayColor
                            },
                            radius = radius,
                            center = pt
                        )
                        if (isSel) {
                            drawCircle(
                                color = AmberGold,
                                radius = 15f,
                                center = pt,
                                style = Stroke(width = 2.5f)
                            )
                        }
                    }

                    val playerPt = toScreen(profile.worldX, profile.worldZ)
                    drawCircle(color = playerMarkerColor.copy(alpha = 0.30f), radius = 18f, center = playerPt)
                    drawCircle(color = playerMarkerColor, radius = 8f, center = playerPt)
                    drawCircle(color = Color.White, radius = 3.5f, center = playerPt)
                }

                Surface(
                    color = ObsidianSlate.copy(alpha = 0.85f),
                    shape = RoundedCornerShape(10.dp),
                    modifier = Modifier
                        .align(Alignment.TopStart)
                        .padding(10.dp)
                        .border(1.dp, SlateBorder, RoundedCornerShape(10.dp))
                ) {
                    Row(
                        modifier = Modifier.padding(horizontal = 10.dp, vertical = 6.dp),
                        horizontalArrangement = Arrangement.spacedBy(12.dp),
                        verticalAlignment = Alignment.CenterVertically
                    ) {
                        LegendDot(color = motorwayColor, label = "Motorway")
                        LegendDot(color = railColor, label = "Rail / Sea")
                        LegendDot(color = playerMarkerColor, label = "Your Rig")
                    }
                }

                Surface(
                    color = ObsidianSlate.copy(alpha = 0.85f),
                    shape = RoundedCornerShape(8.dp),
                    modifier = Modifier
                        .align(Alignment.BottomStart)
                        .padding(10.dp)
                ) {
                    Text(
                        text = "40 km × 40 km Continental Europe • Tap any node",
                        style = MaterialTheme.typography.labelSmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                        modifier = Modifier.padding(horizontal = 10.dp, vertical = 5.dp)
                    )
                }
            }
        }

        Card(
            colors = CardDefaults.cardColors(containerColor = CharcoalPanel),
            shape = RoundedCornerShape(14.dp),
            modifier = Modifier
                .weight(0.35f)
                .fillMaxHeight()
                .border(1.dp, SlateBorder, RoundedCornerShape(14.dp))
        ) {
            Column(
                modifier = Modifier
                    .fillMaxSize()
                    .padding(14.dp)
                    .verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(10.dp)
            ) {
                Text(selectedCity.name.uppercase(), style = MaterialTheme.typography.titleLarge, color = AmberGold)
                Text("${selectedCity.country} • ${selectedCity.regionTag}", style = MaterialTheme.typography.labelSmall, color = SkyBlueAccent)
                Text(selectedCity.description, style = MaterialTheme.typography.bodyMedium, color = MaterialTheme.colorScheme.onSurfaceVariant)

                FlowRow(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    if (selectedCity.hasRailTerminal) FacilityBadge(Icons.Filled.DirectionsRailway, "Rail Hub")
                    if (selectedCity.hasPort) FacilityBadge(Icons.Filled.Anchor, "Ro-Ro Seaport")
                    if (selectedCity.hasAirport) FacilityBadge(Icons.Filled.FlightTakeoff, "Runway")
                }

                Text(
                    text = String.format(Locale.US, "Distance from current position: %.1f km", distFromTruckKm),
                    style = MaterialTheme.typography.labelSmall,
                    color = MaterialTheme.colorScheme.onSurface
                )

                Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    Button(
                        onClick = { onRelocateToCity(selectedCity.id) },
                        enabled = !isSaving,
                        colors = ButtonDefaults.buttonColors(containerColor = SkyBlueAccent, contentColor = ObsidianSlate),
                        shape = RoundedCornerShape(10.dp),
                        modifier = Modifier.weight(1f).heightIn(min = 48.dp).testTag("map_relocate_button")
                    ) {
                        Icon(Icons.Filled.NearMe, contentDescription = null, modifier = Modifier.size(16.dp))
                        Spacer(modifier = Modifier.width(6.dp))
                        Text("Dispatch Here", style = MaterialTheme.typography.labelLarge)
                    }
                    Button(
                        onClick = onDriveNow,
                        colors = ButtonDefaults.buttonColors(containerColor = EmeraldDrive, contentColor = ObsidianSlate),
                        shape = RoundedCornerShape(10.dp),
                        modifier = Modifier.heightIn(min = 48.dp).testTag("map_drive_button")
                    ) {
                        Icon(Icons.Filled.LocalShipping, contentDescription = null, modifier = Modifier.size(16.dp))
                        Spacer(modifier = Modifier.width(4.dp))
                        Text("DRIVE", style = MaterialTheme.typography.labelLarge)
                    }
                }

                HorizontalDivider(color = SlateBorder)

                Text("EUROPEAN HUBS", style = MaterialTheme.typography.labelSmall, color = MaterialTheme.colorScheme.onSurfaceVariant)

                FlowRow(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    PanEuropeanCatalog.cities.forEach { city ->
                        val active = city.id == selectedCityId
                        Surface(
                            color = if (active) SkyBlueContainer else ElevatedSlate,
                            shape = RoundedCornerShape(8.dp),
                            modifier = Modifier
                                .heightIn(min = 40.dp)
                                .clip(RoundedCornerShape(8.dp))
                                .border(1.dp, if (active) SkyBlueAccent else SlateBorder, RoundedCornerShape(8.dp))
                                .clickable { onSelectCity(city.id) }
                                .testTag("map_city_chip_${city.id}")
                        ) {
                            Row(
                                modifier = Modifier.padding(horizontal = 10.dp, vertical = 8.dp),
                                verticalAlignment = Alignment.CenterVertically,
                                horizontalArrangement = Arrangement.spacedBy(4.dp)
                            ) {
                                if (city.id == profile.homeCityId) {
                                    Icon(Icons.Filled.GpsFixed, contentDescription = "Current region", tint = AmberGold, modifier = Modifier.size(13.dp))
                                }
                                Text(
                                    text = city.name,
                                    style = MaterialTheme.typography.bodyMedium,
                                    fontWeight = if (active) FontWeight.Bold else FontWeight.Normal,
                                    color = if (active) SkyBlueAccent else MaterialTheme.colorScheme.onSurface
                                )
                            }
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun LegendDot(color: Color, label: String) {
    Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(5.dp)) {
        Box(modifier = Modifier.size(9.dp).background(color, RoundedCornerShape(5.dp)))
        Text(text = label, style = MaterialTheme.typography.labelSmall, color = MaterialTheme.colorScheme.onSurface)
    }
}

@Composable
private fun FacilityBadge(icon: ImageVector, label: String) {
    Surface(
        color = ElevatedSlate,
        shape = RoundedCornerShape(6.dp),
        modifier = Modifier.border(1.dp, SlateBorder, RoundedCornerShape(6.dp))
    ) {
        Row(
            modifier = Modifier.padding(horizontal = 8.dp, vertical = 4.dp),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(4.dp)
        ) {
            Icon(icon, contentDescription = null, tint = AmberGold, modifier = Modifier.size(14.dp))
            Text(label, style = MaterialTheme.typography.labelSmall, color = MaterialTheme.colorScheme.onSurface)
        }
    }
}
