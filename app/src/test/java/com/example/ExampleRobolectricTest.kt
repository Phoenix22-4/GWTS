package com.example

import android.content.Context
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.assertTextEquals
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithTag
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.test.core.app.ApplicationProvider
import com.example.gwts.career.DriverCareerProfile
import com.example.gwts.career.PanEuropeanCatalog
import com.example.gwts.ui.CareerSetupScreen
import com.example.gwts.ui.CareerUiState
import com.example.gwts.ui.EtsHomeHubScreen
import com.example.gwts.ui.GwtsTheme
import com.example.gwts.ui.VehicleDashboardOverlay
import com.example.gwts.ui.VehicleDashboardState
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config

@RunWith(RobolectricTestRunner::class)
@Config(sdk = [36], qualifiers = "w960dp-h540dp-land")
class ExampleRobolectricTest {

    @get:Rule
    val composeRule = createComposeRule()

    @Test
    fun `read string from context`() {
        val context = ApplicationProvider.getApplicationContext<Context>()
        val appName = context.getString(R.string.app_name)
        assertEquals("GWTS", appName)
    }

    @Test
    fun `vehicle dashboard overlay displays speed rpm fuel gear and toggles cleanly`() {
        var expandedState by mutableStateOf(true)
        var dash by mutableStateOf(
            VehicleDashboardState(
                speedKmh = 104f,
                engineRpm = 1650f,
                redlineRpm = 2400f,
                fuelRatio = 0.72f,
                currentGear = 6,
                gearSelector = 3,
                parkingBrake = false,
                vehicleTitle = "Scania R730 V8",
                maxSpeedKmh = 95,
                isExpanded = expandedState
            )
        )

        composeRule.setContent {
            GwtsTheme {
                VehicleDashboardOverlay(
                    state = dash.copy(isExpanded = expandedState),
                    onToggleExpand = { expandedState = !expandedState }
                )
            }
        }

        composeRule.onNodeWithTag("vehicle_dashboard_overlay").assertIsDisplayed()
        composeRule.onNodeWithTag("dashboard_gear_badge", useUnmergedTree = true).assertIsDisplayed()
        composeRule.onNodeWithTag("dashboard_speed_value", useUnmergedTree = true).assertTextEquals("104")
        composeRule.onNodeWithTag("dashboard_rpm_value", useUnmergedTree = true).assertTextEquals("1650")
        composeRule.onNodeWithTag("dashboard_fuel_value", useUnmergedTree = true).assertTextEquals("72%")

        composeRule.onNodeWithTag("dashboard_toggle_button").performClick()
        composeRule.waitForIdle()
        assertEquals(false, expandedState)
    }

    @Test
    fun `onboarding supports guest entry and home hub shows link google CTA`() {
        val context = ApplicationProvider.getApplicationContext<Context>()
        PanEuropeanCatalog.ensureLoaded(context)
        var createdGuest = false

        composeRule.setContent {
            GwtsTheme {
                CareerSetupScreen(
                    state = CareerUiState.NeedsOnboarding(isSignedIn = false),
                    onGoogleSignIn = {},
                    onCreateCareer = { _, _, _, _, forceGuest ->
                        createdGuest = forceGuest
                    }
                )
            }
        }

        composeRule.onNodeWithTag("guest_mode_button")
            .performScrollTo()
            .assertIsDisplayed()
            .performClick()
        assertTrue(createdGuest)
    }

    @Test
    fun `home hub renders guest banner link button when in guest mode`() {
        val context = ApplicationProvider.getApplicationContext<Context>()
        PanEuropeanCatalog.ensureLoaded(context)
        var linkClicked = false

        composeRule.setContent {
            GwtsTheme {
                EtsHomeHubScreen(
                    state = CareerUiState.Ready(
                        profile = DriverCareerProfile(
                            userId = "guest_local",
                            driverName = "Alex Mercer",
                            companyName = "EuroHaul",
                            homeCityId = "paris"
                        ),
                        activeJob = null,
                        jobHistory = emptyList(),
                        freightBoard = emptyList(),
                        isGuestMode = true
                    ),
                    onSelectTab = {},
                    onSelectMapCity = {},
                    onRelocateToCity = {},
                    onSelectVehicle = {},
                    onAcceptOffer = {},
                    onCancelActiveJob = {},
                    onSaveSettings = { _, _, _, _, _, _, _, _, _ -> },
                    onDriveClick = {},
                    onLinkGoogleClick = { linkClicked = true },
                    onResolveGuestCloudChoice = {},
                    onSignOutClick = {},
                    onDismissBanner = {}
                )
            }
        }

        composeRule.onNodeWithTag("guest_hub_banner").assertIsDisplayed()
        composeRule.onNodeWithTag("link_google_button").assertIsDisplayed().performClick()
        assertTrue(linkClicked)
    }
}
