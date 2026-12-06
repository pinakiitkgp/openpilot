# Building & Running StarPilot CarPlay Live View on MacBook Air (Xcode)

This folder (`carplay-live-view/`) is synced with `natehuby76/starpilot-galaxy-ios` (`ios-companion-live-view` @ `d65d48e5`) and connects to your Comma 4's existing **StarPort HeadunitPad (TCP port `5277`)** listener. Your Comma 4 (`pbm-star-angle-xcp-radar`) already has the StarPort server built and ready.

---

## Step 1: Install Xcode on Your MacBook Air

1. Free up at least **40–50 GB** of storage on your MacBook Air (Xcode + the iOS SDK & Simulator are large).
2. Open the **App Store** on macOS, search for **Xcode**, and click **Get / Install**.
3. Open **Xcode** once so it finishes installing components, and accept the license agreement.
4. Make sure **iOS Platform Support** is installed (**Xcode → Settings → Components / Platforms → iOS**).
5. In Terminal, install Command Line Tools if prompted:
   ```sh
   xcode-select --install
   ```

---

## Step 2: Clone Your Repo on the Mac

Open **Terminal** on your MacBook Air and run:

```sh
git clone -b pbm-star-angle-xcp-radar https://github.com/pinakiitkgp/openpilot.git
cd openpilot/carplay-live-view
```

---

## Step 3: Free Sanity Test in Xcode CarPlay Simulator (No Paid Developer Account Needed)

Before paying for Apple Developer or waiting on CarPlay approval, verify everything builds and renders in the Simulator:

1. Open the project in Xcode:
   ```sh
   open GalaxyBluetooth.xcodeproj
   ```
2. At the top toolbar, select scheme **GalaxyBluetooth** and an **iPhone Simulator** destination (for example, `iPhone 16` or `iPhone 15`).
3. Press **Cmd + R** (Build & Run).
4. Once the iPhone Simulator boots, in the Simulator menu bar click:
   **I/O → External Displays → CarPlay**.
5. Open **StarPilot** on the CarPlay Simulator screen to confirm the CarPlay window and the persistent top bar (**Live View** | **Low delay** | **Frame test**) launch without errors.

> Note: Simulator builds do not need your Team ID changed unless Xcode asks for a signing team on device builds.

---

## Step 4: Enroll in Apple Developer & Request CarPlay Navigation Entitlement

To install onto a **physical iPhone** and appear on your **Honda CR-V CarPlay screen**, you need:

1. **Paid Apple Developer Program (\$99/year):**
   - Enroll at <https://developer.apple.com/programs/> using your Apple ID.
   - Wait for enrollment activation (can take a few hours to 48 hours).
2. **Add your account in Xcode & find your Team ID:**
   - Open **Xcode → Settings (Cmd + ,) → Accounts → `+` → Apple ID** and sign in.
   - Open <https://developer.apple.com/account> → **Membership details** and copy your 10-character **Team ID** (for example `ABCDE12345`).
3. **Request Apple's CarPlay Navigation (`carplay-maps`) Entitlement:**
   - CarPlay Live View renders video into CarPlay's `CPWindow`, which iOS only grants to apps carrying `com.apple.developer.carplay-maps` (plus `com.apple.developer.carplay-driving-task`).
   - Request CarPlay entitlement from Apple at: <https://developer.apple.com/contact/carplay/> (select **Navigation** app category; note why TestFlight/App Store review would reject live video in `CPWindow`, which is why you are building locally in Xcode for private testing).
   - **Important:** Without Apple's CarPlay entitlement enabled on your Team & App ID, iOS will refuse to provision `com.apple.developer.carplay-maps` onto a physical iPhone. If you want to install just the iPhone companion app before CarPlay approval arrives, temporarily remove the `com.apple.developer.carplay-maps` and `com.apple.developer.carplay-driving-task` keys from `GalaxyBluetooth/CarPlay.entitlements` (the app will run on your iPhone, not on the CR-V CarPlay display).
4. **Create Identifiers in Apple Developer Portal** (once CarPlay entitlement is approved on your account):
   - Go to **Certificates, Identifiers & Profiles → Identifiers → App Groups → `+`**:
     - Create `group.<YOUR_BUNDLE_ID>` (example: `group.com.pinak.starpilot`).
   - Go to **Identifiers → App IDs → `+`**:
     - Create main App ID: `<YOUR_BUNDLE_ID>` (example: `com.pinak.starpilot`). Enable **App Groups** (select `group.<YOUR_BUNDLE_ID>`) and **Additional Capabilities → CarPlay Navigation App** (and **CarPlay Driving Task** if used).
     - Create Share Extension App ID: `<YOUR_BUNDLE_ID>.share` (example: `com.pinak.starpilot.share`). Enable **App Groups** (select `group.<YOUR_BUNDLE_ID>`).

---

## Step 5: Configure Local Signing & Deploy to iPhone via USB

1. Pick a unique reverse-DNS bundle ID prefix matching Step 4 (example: `com.pinak.starpilot`) and run the helper script from `openpilot/carplay-live-view`:
   ```sh
   chmod +x configure-local-signing.sh
   ./configure-local-signing.sh <YOUR_10_CHAR_TEAM_ID> com.pinak.starpilot --no-push
   ```
   (`--no-push` removes `aps-environment` so you don't need a Push Notifications provisioning capability for Sentry push.)
2. On your **iPhone**:
   - Connect your iPhone to the MacBook Air via USB and tap **Trust This Computer**.
   - Go to **Settings → Privacy & Security → Developer Mode → On** and restart your iPhone if prompted.
3. In **Xcode**:
   - Select your **physical iPhone** as the run target in the top toolbar.
   - Select the `GalaxyBluetooth` project in the left navigator → check **Signing & Capabilities** for both the `GalaxyBluetooth` target and the `StarPilotShare` target (make sure **Automatically manage signing** is checked and no red signing errors appear).
   - Press **Cmd + R** to build and install onto your iPhone.
4. On your **iPhone** (first run):
   - If iOS asks you to trust your developer certificate, open **Settings → General → VPN & Device Management**, tap your Developer App certificate, and tap **Trust**.

---

## Step 6: Run CarPlay Live View with Comma 4 (While Parked)

No Comma 4 code changes are needed.

1. Connect your **iPhone** and **Comma 4** to the **same local Wi-Fi** (Comma 4 hotspot or home Wi-Fi; local LAN only — no Tunnel or Bluetooth fallback for video).
2. On your Comma 4 / Galaxy UI (while parked):
   - Open **StarPort** settings, enable StarPort, select **HeadunitPad** mode, keep port **`5277`**, and start/connect it.
3. Open **StarPilot** on your iPhone and verify **Local Wi-Fi** shows connected to your Comma 4.
4. Plug your iPhone into your **Honda CR-V CarPlay** USB port.
5. Open **StarPilot** on the CarPlay head unit → tap **Live View** (or **Low delay** / **Frame test** in the top bar).
6. On the first connection, approve **Trust local comma** to pin your Comma 4's TLS certificate.
