package com.ajayjadhao.inspectionrover;

import android.app.Activity;
import android.content.Context;
import android.graphics.Color;
import android.net.nsd.NsdManager;
import android.net.nsd.NsdServiceInfo;
import android.net.wifi.WifiManager;
import android.os.Build;
import android.os.Bundle;
import android.view.Window;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import java.net.Inet4Address;
import java.net.InetAddress;

public class MainActivity extends Activity {
    private WebView webView;
    private NsdManager nsdManager;
    private NsdManager.DiscoveryListener discoveryListener;
    private WifiManager.MulticastLock multicastLock;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Window win = getWindow();
        win.setStatusBarColor(Color.parseColor("#090d16"));
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O_MR1) {
            win.setNavigationBarColor(Color.parseColor("#090d16"));
        }

        webView = new WebView(this);
        webView.setBackgroundColor(Color.parseColor("#090d16"));
        WebSettings ws = webView.getSettings();
        ws.setJavaScriptEnabled(true);
        ws.setDomStorageEnabled(true);
        ws.setMixedContentMode(WebSettings.MIXED_CONTENT_ALWAYS_ALLOW);
        ws.setAllowFileAccess(true);

        webView.setWebViewClient(new WebViewClient() {
            @Override
            public void onPageFinished(WebView view, String url) {
                super.onPageFinished(view, url);
                startPiDiscovery();
            }
        });

        setContentView(webView);
        webView.loadUrl("file:///android_asset/index.html");
    }

    private void notifyPiIp(final String ip) {
        if (ip == null || ip.isEmpty() || webView == null) return;
        runOnUiThread(() -> webView.evaluateJavascript(
            "window.onPiDiscovered && window.onPiDiscovered('" + ip + "')", null
        ));
    }

    private void startPiDiscovery() {
        new Thread(() -> {
            try {
                InetAddress[] addrs = InetAddress.getAllByName("roverpi.local");
                for (InetAddress a : addrs) {
                    if (a instanceof Inet4Address) {
                        notifyPiIp(a.getHostAddress());
                        return;
                    }
                }
            } catch (Exception ignored) {
            }
        }).start();

        try {
            WifiManager wifi = (WifiManager) getApplicationContext().getSystemService(Context.WIFI_SERVICE);
            if (wifi != null && multicastLock == null) {
                multicastLock = wifi.createMulticastLock("roverMdns");
                multicastLock.setReferenceCounted(true);
                multicastLock.acquire();
            }
            nsdManager = (NsdManager) getSystemService(Context.NSD_SERVICE);
            if (nsdManager == null || discoveryListener != null) return;

            discoveryListener = new NsdManager.DiscoveryListener() {
                @Override public void onDiscoveryStarted(String regType) {}
                @Override public void onServiceFound(NsdServiceInfo service) {
                    if (service.getServiceName() != null &&
                        service.getServiceName().toLowerCase().contains("roverpi")) {
                        nsdManager.resolveService(service, new NsdManager.ResolveListener() {
                            @Override public void onResolveFailed(NsdServiceInfo s, int err) {}
                            @Override public void onServiceResolved(NsdServiceInfo resolved) {
                                InetAddress host = resolved.getHost();
                                if (host != null && host.getHostAddress() != null) {
                                    notifyPiIp(host.getHostAddress());
                                }
                            }
                        });
                    }
                }
                @Override public void onServiceLost(NsdServiceInfo service) {}
                @Override public void onDiscoveryStopped(String serviceType) {}
                @Override public void onStartDiscoveryFailed(String serviceType, int errorCode) {}
                @Override public void onStopDiscoveryFailed(String serviceType, int errorCode) {}
            };
            nsdManager.discoverServices("_workstation._tcp.", NsdManager.PROTOCOL_DNS_SD, discoveryListener);
        } catch (Exception ignored) {
        }
    }

    @Override
    protected void onDestroy() {
        try {
            if (nsdManager != null && discoveryListener != null) {
                nsdManager.stopServiceDiscovery(discoveryListener);
            }
        } catch (Exception ignored) {
        }
        try {
            if (multicastLock != null && multicastLock.isHeld()) {
                multicastLock.release();
            }
        } catch (Exception ignored) {
        }
        super.onDestroy();
    }
}
