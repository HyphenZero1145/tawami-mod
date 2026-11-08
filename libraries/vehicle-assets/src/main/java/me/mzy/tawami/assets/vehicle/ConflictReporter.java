package me.mzy.tawami.assets.vehicle;

import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import java.util.List;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.function.Consumer;

/**
 * Reports asset-path conflicts found by {@link AssetScanner}. Always writes a
 * log warning; when the policy enables {@code notify}, additionally posts a
 * one-time (per logical path, process-wide) in-game chat message so a recurring
 * duplicate is surfaced once instead of on every vehicle spawn.
 *
 * <p>The host installs a notification sink; headless use only logs conflicts.
 */
public final class ConflictReporter {

    public static final ConflictReporter INSTANCE = new ConflictReporter();

    // Local logger (same name as Tawami.LOGGER) so reporting never forces the
    // Tawami class to initialise in a headless unit-test JVM.
    private static final Logger LOGGER = LoggerFactory.getLogger("tawami");

    private volatile Consumer<String> chatSink;
    private final Set<String> reportedChat = ConcurrentHashMap.newKeySet();

    private ConflictReporter() {
    }

    /** Installs the host notification sink; {@code null} disables notifications. */
    public void setChatSink(Consumer<String> sink) {
        this.chatSink = sink;
    }

    public void report(String logicalKey, String winnerAddress, List<String> loserAddresses, boolean notify) {
        StringBuilder message = new StringBuilder();
        message.append("Asset conflict for '").append(logicalKey).append("': using ").append(winnerAddress);
        if (loserAddresses != null && !loserAddresses.isEmpty()) {
            message.append("; also found ").append(String.join(", ", loserAddresses));
        }
        String text = message.toString();
        LOGGER.warn("Tawami: {}", text);
        if (notify && reportedChat.add(logicalKey)) {
            postChat("[Tawami] " + text);
        }
    }

    private void postChat(String message) {
        Consumer<String> sink = chatSink;
        if (sink != null) {
            sink.accept(message);
            return;
        }
    }
}
