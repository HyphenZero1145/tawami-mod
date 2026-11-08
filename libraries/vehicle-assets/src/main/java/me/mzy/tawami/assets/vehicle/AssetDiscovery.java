package me.mzy.tawami.assets.vehicle;

import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import java.io.File;
import java.io.IOException;
import java.nio.file.FileVisitResult;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.SimpleFileVisitor;
import java.nio.file.attribute.BasicFileAttributes;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.function.Consumer;
import java.util.zip.ZipFile;

/** Shared filesystem/archive traversal for loading and command completion. */
final class AssetDiscovery {
    private static final Logger LOGGER = LoggerFactory.getLogger("tawami");
    private AssetDiscovery() {
    }

    static void visit(List<File> roots, Consumer<ResolvedEntry> consumer) {
        Set<String> seenFiles = new HashSet<>();
        if (roots == null) return;
        for (int index = 0; index < roots.size(); index++) {
            File root = roots.get(index);
            if (root == null || !root.isDirectory()) continue;
            File[] children = root.listFiles();
            if (children == null) continue;
            Arrays.sort(children, Comparator.comparing(File::getName, String.CASE_INSENSITIVE_ORDER));
            for (File child : children) {
                if (child.isDirectory()) {
                    // A user-folder root may itself contain a vehicles directory.
                    File container = child.getName().equalsIgnoreCase("vehicles") ? root : child;
                    // Direct namespace folders need vehicles/ in both their logical
                    // path and physical source path. Preserve legacy common folders.
                    if (root.getName().equalsIgnoreCase("vehicles")
                            && !AssetScanner.isLegacyCommonContainer(child.getName())) {
                        container = root.getAbsoluteFile().getParentFile();
                    }
                    walk(child.toPath(), source(container, index), seenFiles, consumer);
                } else if (isZip(child.toPath())) {
                    archive(child, index, seenFiles, consumer);
                }
            }
        }
    }

    private static AssetSource source(File file, int rootIndex) {
        return new AssetSource(file, file.isFile(), rootIndex, AssetScanner.canonicalPath(file));
    }

    private static void walk(Path directory, AssetSource source, Set<String> seen,
                             Consumer<ResolvedEntry> consumer) {
        Path base = source.file().toPath().toAbsolutePath().normalize();
        try {
            // No FOLLOW_LINKS: directory symlinks cannot introduce traversal cycles.
            Files.walkFileTree(directory, new SimpleFileVisitor<>() {
                @Override
                public FileVisitResult preVisitDirectory(Path dir, BasicFileAttributes attrs) {
                    return dir.getFileName().toString().equals("__MACOSX")
                            ? FileVisitResult.SKIP_SUBTREE : FileVisitResult.CONTINUE;
                }

                @Override
                public FileVisitResult visitFile(Path path, BasicFileAttributes attrs) {
                    if (attrs.isRegularFile()) {
                        if (isZip(path)) {
                            archive(path.toFile(), source.rootIndex(), seen, consumer);
                        } else if (seen.add(AssetScanner.canonicalPath(path.toFile()))) {
                            String entry = base.relativize(path.toAbsolutePath().normalize()).toString().replace('\\', '/');
                            consumer.accept(new ResolvedEntry(source, entry, logicalPath(entry), attrs.lastModifiedTime().toMillis()));
                        }
                    }
                    return FileVisitResult.CONTINUE;
                }

                @Override
                public FileVisitResult visitFileFailed(Path file, IOException error) {
                    LOGGER.warn("Failed to scan asset path {}: {}", file, error.getMessage());
                    return FileVisitResult.CONTINUE;
                }
            });
        } catch (IOException e) {
            LOGGER.warn("Failed to scan asset directory {}", directory, e);
        }
    }

    private static boolean isZip(Path path) {
        return path.getFileName().toString().toLowerCase(Locale.ROOT).endsWith(".zip");
    }

    private static void archive(File file, int rootIndex, Set<String> seen, Consumer<ResolvedEntry> consumer) {
        AssetSource source = source(file, rootIndex);
        if (!seen.add(source.id())) return;
        try (ZipFile zip = new ZipFile(file)) {
            var entries = zip.entries();
            while (entries.hasMoreElements()) {
                var entry = entries.nextElement();
                if (!entry.isDirectory() && !entry.getName().contains("__MACOSX")) {
                    consumer.accept(new ResolvedEntry(source, entry.getName(), logicalPath(entry.getName()), entry.getTime()));
                }
            }
        } catch (IOException e) {
            LOGGER.warn("Failed to scan asset archive {}", file, e);
        }
    }

    /** Strip optional mod wrappers from the conflict key, retaining real entry names for I/O. */
    private static String logicalPath(String path) {
        String normalized = path.replace('\\', '/').toLowerCase(Locale.ROOT);
        int marker = normalized.lastIndexOf("/vehicles/");
        return marker >= 0 ? normalized.substring(marker + 1) : normalized;
    }
}
