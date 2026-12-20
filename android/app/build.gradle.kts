plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

android {
    namespace = "hu.viktornagy.scout"
    compileSdk = 35

    defaultConfig {
        applicationId = "hu.viktornagy.scout"
        minSdk = 26
        targetSdk = 34
        versionCode = (System.getenv("GITHUB_RUN_NUMBER") ?: "1").toInt()
        versionName = "0.1." + (System.getenv("GITHUB_RUN_NUMBER") ?: "0")
    }
    signingConfigs {
        create("release") {
            storeFile = rootProject.file("scout-release.jks")
            storePassword = "scoutpass"
            keyAlias = "scout"
            keyPassword = "scoutpass"
        }
    }
    buildTypes {
        release {
            isMinifyEnabled = false
            signingConfig = signingConfigs.getByName("release")
        }
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
    kotlinOptions { jvmTarget = "17" }
}

dependencies {
    // SSH client for the Robot shell (maintained JSch fork)
    implementation("com.github.mwiede:jsch:0.2.21")
}
