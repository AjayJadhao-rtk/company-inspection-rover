package com.ajayjadhao.inspectionrover;

import android.app.Activity;
import android.content.ClipData;
import android.content.ClipboardManager;
import android.content.ContentValues;
import android.content.Context;
import android.content.Intent;
import android.graphics.Color;
import android.net.Uri;
import android.net.nsd.NsdManager;
import android.net.nsd.NsdServiceInfo;
import android.net.wifi.WifiManager;
import android.os.Build;
import android.os.Bundle;
import android.os.Environment;
import android.provider.MediaStore;
import android.util.Base64;
import android.view.Window;
import android.webkit.JavascriptInterface;
import android.webkit.WebResourceRequest;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.widget.Toast;
import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.NetworkInterface;
import java.net.Socket;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.Collections;
import java.util.Enumeration;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicBoolean;

public class MainActivity extends Activity {
    private WebView webView;
    private NsdManager nsdManager;
    private NsdManager.DiscoveryListener discoveryListener;
    private WifiManager.MulticastLock multicastLock;
    private final AtomicBoolean scanning = new AtomicBoolean(false);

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
        ws.setAllowFileAccess(false);
        ws.setAllowFileAccessFromFileURLs(false);
        ws.setAllowUniversalAccessFromFileURLs(false);
        ws.setGeolocationEnabled(false);
        webView.addJavascriptInterface(new AndroidBridge(), "AndroidBridge");

        webView.setWebViewClient(new WebViewClient() {
            @Override
            public boolean shouldOverrideUrlLoading(WebView view, WebResourceRequest request) {
                Uri uri = request != null ? request.getUrl() : null;
                String s = uri != null ? uri.toString() : "";
                if (s.startsWith("file:///android_asset/")) {
                    return false;
                }
                if (s.startsWith("http://") || s.startsWith("https://")) {
                    try {
                        startActivity(new Intent(Intent.ACTION_VIEW, uri));
                    } catch (Exception ignored) {
                    }
                }
                return true;
            }

            @Override
            public void onPageFinished(WebView view, String url) {
                super.onPageFinished(view, url);
                startPiDiscovery();
            }
        });

        setContentView(webView);
        webView.loadUrl("file:///android_asset/index.html");
    }

    public class AndroidBridge {
        @JavascriptInterface
        public void rescanPi() {
            scanLanForPort8765();
            scanLanForCamera8080();
            scanLanForWeb8000();
        }

        @JavascriptInterface
        public void rescanCam() {
            scanLanForCamera8080();
        }

        @JavascriptInterface
        public void rescanWeb() {
            scanLanForWeb8000();
        }

        @JavascriptInterface
        public void openWebUrl(final String url) {
            if (url == null || (!url.startsWith("http://") && !url.startsWith("https://"))) {
                runOnUiThread(() -> Toast.makeText(MainActivity.this, "Invalid web server URL", Toast.LENGTH_SHORT).show());
                return;
            }
            runOnUiThread(() -> {
                try {
                    startActivity(new Intent(Intent.ACTION_VIEW, Uri.parse(url)));
                } catch (Exception e) {
                    Toast.makeText(MainActivity.this, "Cannot open URL: " + e.getMessage(), Toast.LENGTH_SHORT).show();
                }
            });
        }

        @JavascriptInterface
        public void copyText(final String text) {
            runOnUiThread(() -> {
                try {
                    ClipboardManager cm = (ClipboardManager) getSystemService(Context.CLIPBOARD_SERVICE);
                    if (cm != null) {
                        cm.setPrimaryClip(ClipData.newPlainText("Rover Remote Link", text));
                        Toast.makeText(MainActivity.this, "Copied: " + text, Toast.LENGTH_SHORT).show();
                    }
                } catch (Exception e) {
                    Toast.makeText(MainActivity.this, "Copy failed: " + e.getMessage(), Toast.LENGTH_SHORT).show();
                }
            });
        }

        @JavascriptInterface
        public void saveRecording(final String base64Data, final String filename) {
            new Thread(() -> {
                try {
                    byte[] bytes = Base64.decode(base64Data, Base64.DEFAULT);
                    String safeName = filename.replaceAll("[^a-zA-Z0-9._-]", "_");
                    String mime = safeName.endsWith(".mp4") ? "video/mp4" : "video/webm";
                    if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
                        ContentValues values = new ContentValues();
                        values.put(MediaStore.Downloads.DISPLAY_NAME, safeName);
                        values.put(MediaStore.Downloads.MIME_TYPE, mime);
                        values.put(MediaStore.Downloads.RELATIVE_PATH, Environment.DIRECTORY_DOWNLOADS + "/InspectionRover");
                        Uri uri = getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, values);
                        if (uri != null) {
                            try (OutputStream os = getContentResolver().openOutputStream(uri)) {
                                if (os != null) os.write(bytes);
                            }
                        }
                    } else {
                        File dir = new File(Environment.getExternalStoragePublicDirectory(Environment.DIRECTORY_DOWNLOADS), "InspectionRover");
                        if (!dir.exists()) dir.mkdirs();
                        try (FileOutputStream fos = new FileOutputStream(new File(dir, safeName))) {
                            fos.write(bytes);
                        }
                    }
                    runOnUiThread(() -> Toast.makeText(MainActivity.this, "Saved to Downloads/InspectionRover/" + safeName, Toast.LENGTH_LONG).show());
                } catch (Exception e) {
                    runOnUiThread(() -> Toast.makeText(MainActivity.this, "Save failed: " + e.getMessage(), Toast.LENGTH_SHORT).show());
                }
            }).start();
        }
    }

    private static String safeJsStr(String s) {
        return s == null ? "" : s.replaceAll("[^a-zA-Z0-9.:/_-]", "");
    }

    private void notifyPiIp(final String ip) {
        final String safe = safeJsStr(ip);
        if (safe.isEmpty() || webView == null) return;
        runOnUiThread(() -> webView.evaluateJavascript(
            "window.onPiDiscovered && window.onPiDiscovered('" + safe + "')", null
        ));
    }

    private void notifyCamUrl(final String url) {
        final String safe = safeJsStr(url);
        if (safe.isEmpty() || webView == null) return;
        runOnUiThread(() -> webView.evaluateJavascript(
            "window.onCamDiscovered && window.onCamDiscovered('" + safe + "')", null
        ));
    }

    private void notifyWebServerUrl(final String url) {
        final String safe = safeJsStr(url);
        if (safe.isEmpty() || webView == null) return;
        runOnUiThread(() -> webView.evaluateJavascript(
            "window.onWebServerDiscovered && window.onWebServerDiscovered('" + safe + "')", null
        ));
    }

    private interface HostProbe {
        boolean test(String ip);
    }

    private interface IpCallback {
        void onMatch(String ip);
    }

    private boolean isTcpOpen(String ip, int port, int timeoutMs) {
        try (Socket sock = new Socket()) {
            sock.connect(new InetSocketAddress(ip, port), timeoutMs);
            return true;
        } catch (Exception ignored) {
            return false;
        }
    }

    private String httpGetSnippet(String urlStr, int timeoutMs) {
        HttpURLConnection conn = null;
        try {
            conn = (HttpURLConnection) new URL(urlStr).openConnection();
            conn.setConnectTimeout(timeoutMs);
            conn.setReadTimeout(timeoutMs);
            conn.setRequestMethod("GET");
            if (conn.getResponseCode() != 200) return null;
            try (InputStream is = conn.getInputStream()) {
                byte[] buf = new byte[512];
                int n = is.read(buf);
                return n > 0 ? new String(buf, 0, n, StandardCharsets.UTF_8) : "";
            }
        } catch (Exception ignored) {
            return null;
        } finally {
            if (conn != null) conn.disconnect();
        }
    }

    private void scanLanSubnets(int[] priorityHosts, HostProbe probe, IpCallback onFound, AtomicBoolean guard) {
        if (guard != null && !guard.compareAndSet(false, true)) return;
        new Thread(() -> {
            ExecutorService pool = Executors.newFixedThreadPool(36);
            final AtomicBoolean found = new AtomicBoolean(false);
            try {
                Enumeration<NetworkInterface> ifaces = NetworkInterface.getNetworkInterfaces();
                for (NetworkInterface nif : Collections.list(ifaces)) {
                    if (!nif.isUp() || nif.isLoopback()) continue;
                    String name = nif.getName().toLowerCase();
                    if (!(name.contains("wlan") || name.contains("ap") || name.contains("eth") || name.contains("rndis"))) {
                        continue;
                    }
                    for (InetAddress addr : Collections.list(nif.getInetAddresses())) {
                        if (!(addr instanceof Inet4Address)) continue;
                        String ip = addr.getHostAddress();
                        if (ip == null || ip.startsWith("127.")) continue;
                        int lastDot = ip.lastIndexOf('.');
                        if (lastDot <= 0) continue;
                        final String prefix = ip.substring(0, lastDot + 1);
                        final int selfLast = Integer.parseInt(ip.substring(lastDot + 1));
                        for (int p : priorityHosts) {
                            if (p != selfLast) submitSubnetProbe(pool, prefix + p, probe, onFound, found);
                        }
                        for (int host = 1; host <= 254; host++) {
                            if (host == selfLast) continue;
                            submitSubnetProbe(pool, prefix + host, probe, onFound, found);
                        }
                    }
                }
            } catch (Exception ignored) {
            } finally {
                pool.shutdown();
                try {
                    pool.awaitTermination(3, java.util.concurrent.TimeUnit.SECONDS);
                } catch (InterruptedException ignored) {
                }
                if (guard != null) guard.set(false);
            }
        }).start();
    }

    private void submitSubnetProbe(ExecutorService pool, String targetIp, HostProbe probe, IpCallback onFound, AtomicBoolean found) {
        pool.submit(() -> {
            if (found.get()) return;
            if (probe.test(targetIp) && found.compareAndSet(false, true)) {
                onFound.onMatch(targetIp);
            }
        });
    }

    private void scanLanForCamera8080() {
        scanLanSubnets(
            new int[]{215, 12, 100, 101, 2},
            ip -> isTcpOpen(ip, 8080, 220),
            ip -> notifyCamUrl("http://" + ip + ":8080/video"),
            null
        );
    }

    private void scanLanForWeb8000() {
        scanLanSubnets(
            new int[]{131, 100, 101, 2, 10},
            ip -> {
                if (!isTcpOpen(ip, 8000, 220)) return false;
                String body = httpGetSnippet("http://" + ip + ":8000/api/status", 350);
                return body != null && (body.contains("safety_stop") || body.contains("slam_map"));
            },
            ip -> notifyWebServerUrl("http://" + ip + ":8000"),
            null
        );
    }

    private void scanLanForPort8765() {
        scanLanSubnets(
            new int[]{168, 100, 101, 2, 10},
            ip -> isTcpOpen(ip, 8765, 220),
            this::notifyPiIp,
            scanning
        );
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

        scanLanForPort8765();
        scanLanForCamera8080();
        scanLanForWeb8000();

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
                        service.getServiceName().toLowerCase().contains("rover")) {
                        nsdManager.resolveService(service, new NsdManager.ResolveListener() {
                            @Override public void onResolveFailed(NsdServiceInfo s, int err) {}
                            @Override public void onServiceResolved(NsdServiceInfo resolved) {
                                InetAddress host = resolved.getHost();
                                if (host instanceof Inet4Address && host.getHostAddress() != null) {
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
            nsdManager.discoverServices("_http._tcp.", NsdManager.PROTOCOL_DNS_SD, discoveryListener);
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
