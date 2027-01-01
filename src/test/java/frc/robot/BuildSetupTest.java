package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.FileVisitResult;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.SimpleFileVisitor;
import java.nio.file.StandardOpenOption;
import java.nio.file.attribute.BasicFileAttributes;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * Runs the real {@code build.gradle} with Gradle, in a copy of the project, to check the messages a
 * student sees when the setup is wrong. A normal build never reaches them.
 */
class BuildSetupTest {
    private static final Path PROJECT = Path.of("").toAbsolutePath();
    private static final boolean WINDOWS = System.getProperty("os.name").startsWith("Windows");

    /** Not needed by Gradle's setup, and slow to copy. */
    private static final Set<String> SKIP = Set.of(".git", ".gradle", "build", "node_modules");

    private Path copy;

    private record Result(int exitCode, String output) {}

    @BeforeEach
    void copyBuildFiles() throws IOException {
        // Under build/, so `./gradlew clean` removes it. Not deleted here: Windows can still hold a
        // file open when a test ends.
        Path parent = Files.createDirectories(PROJECT.resolve("build/setup-test"));
        copy = Files.createTempDirectory(parent, "project");
        for (String name :
                List.of(
                        "build.gradle",
                        "settings.gradle",
                        "gradlew",
                        "gradlew.bat",
                        "gradle",
                        "vendordeps",
                        ".wpilib")) {
            copyIntoProject(name);
        }
        Files.createDirectory(copy.resolve("lib")); // what a clone without the submodule has
    }

    @Test
    void anEmptyLibSaysHowToGetTheSubmodule() throws Exception {
        Result result = gradle("help");

        assertNotEquals(0, result.exitCode(), result.output());
        assertTrue(result.output().contains("lib/ is empty"), result.output());
        assertTrue(
                result.output().contains("git submodule update --init --recursive"), result.output());
        // A ZIP user may have edits in the old folder, so it must not say to delete it.
        assertTrue(result.output().contains("into a new folder, then copy over"), result.output());
        assertFalse(result.output().contains("delete"), result.output());
    }

    /** Otherwise Gradle can reuse an old test result after only the field file changed. */
    @Test
    void aChangedDeployFileRunsTheTestsAgain() throws Exception {
        checkOutLib();
        Path layout = copy.resolve("src/main/deploy/apriltags/official-test.json");
        Files.createDirectories(layout.getParent());
        Files.writeString(layout, "{}");
        Files.writeString(
                copy.resolve("build.gradle"),
                "\ntasks.register('listTestInputs') { doLast { test.inputs.files.each { println it } } }\n",
                StandardOpenOption.APPEND);

        Result result = gradle("listTestInputs");

        assertEquals(0, result.exitCode(), result.output());
        assertTrue(result.output().contains(layout.getFileName().toString()), result.output());
    }

    /** Listing the file as an input is not enough: an edit that keeps its name must count too. */
    @Test
    void editingADeployFileInPlaceRunsTheTestTaskAgain() throws Exception {
        checkOutLib();
        Path layout = copy.resolve("src/main/deploy/apriltags/official-test.json");
        Files.createDirectories(layout.getParent());
        Files.writeString(layout, "{}");
        Path probe = copy.resolve("src/test/java/ProbeTest.java");
        Files.createDirectories(probe.getParent());
        Files.writeString(probe, "class ProbeTest {\n    @org.junit.jupiter.api.Test\n    void runs() {}\n}\n");

        Result first = gradle("test");
        assertEquals(0, first.exitCode(), first.output());
        // createVersionFile writes the time into a source file, which alone would rerun the tests.
        Result unchanged = gradle("test", "-x", "createVersionFile");
        assertEquals(0, unchanged.exitCode(), unchanged.output());
        assertTrue(unchanged.output().contains("> Task :test UP-TO-DATE"), unchanged.output());

        Files.writeString(layout, "{ }");
        Result edited = gradle("test", "-x", "createVersionFile");

        assertEquals(0, edited.exitCode(), edited.output());
        assertTrue(edited.output().contains("> Task :test"), edited.output());
        assertFalse(edited.output().contains("> Task :test UP-TO-DATE"), edited.output());
    }

    @Test
    void simulateJavaFailsAndPointsToRun() throws Exception {
        checkOutLib();

        Result result = gradle("simulateJava");

        assertNotEquals(0, result.exitCode(), result.output());
        assertTrue(result.output().contains("Use ./gradlew run instead"), result.output());
    }

    /** WPILib alpha 8 lists its own simulateJava task. Ours must give way, not break the build. */
    @Test
    void aSimulateJavaTaskFromAPluginIsKept() throws Exception {
        checkOutLib();
        Path buildFile = copy.resolve("build.gradle");
        String build = Files.readString(buildFile);
        String afterPlugins = "def ROBOT_MAIN_CLASS";
        assertTrue(build.contains(afterPlugins), "build.gradle no longer has: " + afterPlugins);
        Files.writeString(
                buildFile,
                build.replace(
                        afterPlugins,
                        "tasks.register('simulateJava') { doLast { println 'task from the plugin' } }\n"
                                + afterPlugins));

        Result result = gradle("simulateJava");

        assertEquals(0, result.exitCode(), result.output());
        assertTrue(result.output().contains("task from the plugin"), result.output());
    }

    private void checkOutLib() throws IOException {
        // Only what Gradle's setup reads: copying all of lib/ on every run would fill the build folder.
        // Every Gradle file, because the lib can start reading one more: its own CI runs this test too.
        for (Path script : gradleScripts(PROJECT.resolve("lib"))) {
            copyIntoProject("lib/" + script);
        }
        copyIntoProject("lib/vendordeps");
        Files.createDirectories(copy.resolve("lib/src/main/java"));
        Files.createDirectories(copy.resolve("lib/src/portable/java"));
    }

    /** Every Gradle script under {@code root}, in any folder, as a path from {@code root}. */
    private static List<Path> gradleScripts(Path root) throws IOException {
        List<Path> scripts = new ArrayList<>();
        Files.walkFileTree(
                root,
                new SimpleFileVisitor<>() {
                    @Override
                    public FileVisitResult preVisitDirectory(
                            Path directory, BasicFileAttributes attributes) {
                        return !directory.equals(root) && SKIP.contains(directory.getFileName().toString())
                                ? FileVisitResult.SKIP_SUBTREE
                                : FileVisitResult.CONTINUE;
                    }

                    @Override
                    public FileVisitResult visitFile(Path file, BasicFileAttributes attributes) {
                        String name = file.getFileName().toString();
                        if (name.endsWith(".gradle") || name.endsWith(".gradle.kts")) {
                            scripts.add(root.relativize(file));
                        }
                        return FileVisitResult.CONTINUE;
                    }
                });
        return scripts;
    }

    @Test
    void theCopyTakesGradleScriptsFromEveryFolderOfTheLib(@TempDir Path lib) throws IOException {
        for (String name :
                List.of(
                        "build.gradle",
                        "gradle/nested.gradle",
                        "script.gradle.kts",
                        "build/generated.gradle",
                        "node_modules/package/other.gradle",
                        "gradle.properties")) {
            Path file = lib.resolve(name);
            Files.createDirectories(file.getParent());
            Files.writeString(file, "");
        }

        assertEquals(
                Set.of(Path.of("build.gradle"), Path.of("gradle/nested.gradle"), Path.of("script.gradle.kts")),
                Set.copyOf(gradleScripts(lib)));
    }

    private void copyIntoProject(String name) throws IOException {
        Path from = PROJECT.resolve(name);
        Files.walkFileTree(
                from,
                new SimpleFileVisitor<>() {
                    @Override
                    public FileVisitResult preVisitDirectory(
                            Path directory, BasicFileAttributes attributes) {
                        return SKIP.contains(directory.getFileName().toString())
                                ? FileVisitResult.SKIP_SUBTREE
                                : FileVisitResult.CONTINUE;
                    }

                    @Override
                    public FileVisitResult visitFile(Path file, BasicFileAttributes attributes)
                            throws IOException {
                        Path to = copy.resolve(PROJECT.relativize(file).toString());
                        Files.createDirectories(to.getParent());
                        Files.copy(file, to);
                        return FileVisitResult.CONTINUE;
                    }
                });
    }

    /** Offline: the build running this test has already downloaded everything it needs. */
    private Result gradle(String... tasks) throws Exception {
        Path log = copy.resolve("gradle-output.txt");
        List<String> wrapper =
                WINDOWS
                        ? List.of("cmd", "/c", copy.resolve("gradlew.bat").toString())
                        : List.of("sh", copy.resolve("gradlew").toString());
        ProcessBuilder builder = new ProcessBuilder(new ArrayList<>(wrapper));
        // The short idle timeout stops the extra Gradle daemon soon after the tests.
        builder.command().addAll(List.of(tasks));
        builder.command()
                .addAll(List.of("--offline", "--console=plain", "-Dorg.gradle.daemon.idletimeout=10000"));
        builder.directory(copy.toFile());
        builder.environment().put("JAVA_HOME", System.getProperty("java.home"));
        builder.redirectErrorStream(true);
        builder.redirectOutput(log.toFile());

        Process process = builder.start();
        if (!process.waitFor(3, TimeUnit.MINUTES)) {
            process.destroyForcibly();
            throw new AssertionError("Gradle did not finish:\n" + Files.readString(log));
        }
        return new Result(process.exitValue(), Files.readString(log));
    }
}
