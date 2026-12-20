package me.mzy.tawami.assets.vehicle;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;

class VehicleCatalogTest {
    @TempDir
    Path tempDir;

    @Test
    void indexesFolderAndZipContainersWithoutParsingTheirContents() throws IOException {
        Path folderContainer = tempDir.resolve("folder-mod");
        write(folderContainer.resolve("vehicles/Pickup/pickup.jbeam"));
        write(folderContainer.resolve("vehicles/Pickup/D15.pc"));
        write(folderContainer.resolve("vehicles/Pickup/offroad.PC"));
        write(folderContainer.resolve("vehicles/common/shared.jbeam"));
        write(folderContainer.resolve("vehicles/mesh_only/model.dae"));

        Path zipContainer = tempDir.resolve("wrapped-mod.zip");
        try (ZipOutputStream zip = new ZipOutputStream(Files.newOutputStream(zipContainer))) {
            add(zip, "wrapped/vehicles/covet/covet.jbeam");
            add(zip, "wrapped/vehicles/covet/DX.pc");
        }

        VehicleCatalog catalog = VehicleCatalog.scan(List.of(tempDir.toFile()));

        assertEquals(List.of("covet", "pickup"), catalog.vehicleNames());
        assertEquals(List.of("DX.pc"), catalog.pcFiles("COVET"));
        assertEquals(List.of("D15.pc", "offroad.PC"), catalog.pcFiles("pickup"));
        assertEquals(List.of(), catalog.pcFiles("common"));
        assertEquals(List.of(), catalog.pcFiles("mesh_only"));
    }

    private static void write(Path path) throws IOException {
        Files.createDirectories(path.getParent());
        Files.writeString(path, "not parsed");
    }

    @Test
    void indexesNestedArchivesAndDirectUserVehiclesRootTogether() throws IOException {
        Path mods = tempDir.resolve("mods");
        Files.createDirectories(mods.resolve("repo/deep"));
        try (ZipOutputStream zip = new ZipOutputStream(Files.newOutputStream(mods.resolve("repo/deep/ccf.zip")))) {
            add(zip, "vehicles/ccf/ccf.jbeam");
            add(zip, "vehicles/ccf/Base.pc");
        }
        Path vehicles = tempDir.resolve("user/vehicles");
        write(vehicles.resolve("ccf/MyTune.pc"));
        write(vehicles.resolve("config_only/Lonely.pc"));

        VehicleCatalog catalog = VehicleCatalog.scan(List.of(mods.toFile(), vehicles.toFile()));
        assertEquals(List.of("ccf"), catalog.vehicleNames());
        assertEquals(List.of("Base.pc", "MyTune.pc"), catalog.pcFiles("ccf"));
    }

    private static void add(ZipOutputStream zip, String path) throws IOException {
        zip.putNextEntry(new ZipEntry(path));
        zip.write("not parsed".getBytes());
        zip.closeEntry();
    }

    @Test
    void resolvesPerConfigThumbnailThenGenericFallbacks() throws IOException {
        Path folder = tempDir.resolve("mods");
        write(folder.resolve("pickup/vehicles/Pickup/pickup.jbeam"));
        write(folder.resolve("pickup/vehicles/Pickup/D15.pc"));
        write(folder.resolve("pickup/vehicles/Pickup/offroad.pc"));
        write(folder.resolve("pickup/vehicles/Pickup/D15.jpg"), "d15-jpg");
        write(folder.resolve("pickup/vehicles/Pickup/Default.jpg"), "pickup-default");
        write(folder.resolve("midsize/vehicles/midsize/midsize.jbeam"));
        write(folder.resolve("midsize/vehicles/midsize/Base.pc"));
        write(folder.resolve("midsize/vehicles/midsize/Base.PNG"), "base-png");
        write(folder.resolve("midsize/vehicles/midsize/base.jpg"), "base-jpg");
        write(folder.resolve("midsize/vehicles/midsize/logo.png"), "logo");
        write(folder.resolve("midsize/vehicles/midsize/midsize.jpg"), "midsize-jpg");
        write(folder.resolve("novisual/vehicles/novisual/novisual.jbeam"));
        write(folder.resolve("novisual/vehicles/novisual/only.pc"));

        VehicleCatalog catalog = VehicleCatalog.scan(List.of(folder.toFile()));

        VehicleCatalog.Thumbnail d15 = catalog.thumbnail("Pickup", "D15.pc");
        assertNotNull(d15);
        assertArrayEquals("d15-jpg".getBytes(), d15.bytes());
        assertEquals("vehicles/pickup/d15.jpg", d15.path());
        assertEquals("vehicles/pickup/d15.jpg", catalog.thumbnailPath("pickup", "D15.pc"));

        // Config without its own picture falls back to default.*, never to unrelated textures.
        VehicleCatalog.Thumbnail offroad = catalog.thumbnail("PICKUP", "offroad.pc");
        assertNotNull(offroad);
        assertArrayEquals("pickup-default".getBytes(), offroad.bytes());
        assertEquals("vehicles/pickup/default.jpg", offroad.path());

        // Same base name with .jpg and .png: jpg is preferred.
        VehicleCatalog.Thumbnail base = catalog.thumbnail("midsize", "Base.pc");
        assertNotNull(base);
        assertArrayEquals("base-jpg".getBytes(), base.bytes());

        // No config selected yet: default.* first, then <series>.jpg.
        assertArrayEquals("midsize-jpg".getBytes(), catalog.thumbnail("midsize", "").bytes());

        // No usable preview image at all.
        assertNull(catalog.thumbnail("novisual", "only.pc"));
        assertNull(catalog.thumbnail("missing", "x.pc"));
        assertNull(catalog.thumbnail(null, "x.pc"));
    }

    private static void write(Path path, String content) throws IOException {
        Files.createDirectories(path.getParent());
        Files.writeString(path, content);
    }
}
