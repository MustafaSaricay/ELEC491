package com.elec491.carlink

import android.os.Bundle
import android.view.WindowManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.activity.viewModels
import androidx.compose.runtime.getValue
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import com.elec491.carlink.ui.CarLinkTheme
import com.elec491.carlink.ui.ConnectScreen
import com.elec491.carlink.ui.ControlScreen

class MainActivity : ComponentActivity() {
    private val vm: MainViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        setContent {
            CarLinkTheme {
                val link by vm.client.link.collectAsStateWithLifecycle()
                if (link.phase == Phase.Disconnected) ConnectScreen(vm) else ControlScreen(vm)
            }
        }
    }
}
