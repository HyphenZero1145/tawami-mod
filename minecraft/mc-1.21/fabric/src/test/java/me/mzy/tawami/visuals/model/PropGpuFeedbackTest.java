package me.mzy.tawami.visuals.model;

import me.mzy.tawami.simulation.physics.FlexbodyContainer;
import me.mzy.tawami.visuals.render.TransformFeedbackShaderLoader;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import org.lwjgl.glfw.GLFW;
import org.lwjgl.opengl.GL;
import org.lwjgl.opengl.GL11;
import org.lwjgl.opengl.GL13;
import org.lwjgl.opengl.GL15;
import org.lwjgl.opengl.GL20;
import org.lwjgl.opengl.GL30;
import org.lwjgl.opengl.GL31;
import org.lwjgl.system.MemoryUtil;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.FloatBuffer;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Opt-in GPU acceptance for the actual transform-feedback shader, independent of Minecraft startup. */
public class PropGpuFeedbackTest {
    private static final String SHADER = "/assets/tawami/shaders/softbody_transform.vsh";

    /** Returns six floats per vertex: world position xyz followed by normalized normal xyz. */
    public static float[] reconstruct(FlexbodyContainer flex, float[] x, float[] y, float[] z, int count) {
        if (flex == null || x == null || y == null || z == null || count <= 0
                || count > flex.totalVertexCount) throw new IllegalArgumentException("Invalid GPU reconstruction inputs");
        try (FeedbackRunner runner = new FeedbackRunner()) {
            return runner.run(flex, x, y, z, count);
        }
    }

    @Test void hiddenOpenGl32CapturesKnownTranslatedAndRotatedTriangle() throws Exception {
        if (!Boolean.getBoolean("tawami.propGpu")) {
            Assumptions.abort("Opt-in GPU test: rerun with -Dtawami.propGpu=true");
        }
        try (FeedbackRunner runner = new FeedbackRunner()) {
            System.out.printf("GPU acceptance context: %s / %s / %s%n",
                    GL11.glGetString(GL11.GL_VENDOR), GL11.glGetString(GL11.GL_RENDERER), GL11.glGetString(GL11.GL_VERSION));
            FlexbodyContainer rig = triangleRig();
            // Triangle basis rotated +90 degrees around Z and translated to (2,3,4).
            float[] x = {2, 2, 1, 2};
            float[] y = {3, 4, 3, 3};
            float[] z = {4, 4, 4, 5};
            float[] result = runner.run(rig, x, y, z, 3);
            float[] expected = {2,3,4, 0,0,1, 2,4,4, 0,0,1, 1,3,4, 0,0,1};
            assertEquals(expected.length, result.length);
            for (int i = 0; i < expected.length; i++) assertEquals(expected[i], result[i], 2e-5f, "component " + i);
            assertEquals(GL11.GL_NO_ERROR, GL11.glGetError(), "OpenGL error after feedback readback");
        }
    }

    @Test void hiddenOpenGl32SkinsMoreThan65536VerticesViaVboRigAttributes() throws Exception {
        if (!Boolean.getBoolean("tawami.propGpu")) {
            Assumptions.abort("Opt-in GPU test: rerun with -Dtawami.propGpu=true");
        }
        int vertexCount = 70_000;
        FlexbodyContainer rig = new FlexbodyContainer();
        rig.allocateSkinningBuffers(vertexCount);
        for (int i = 0; i < vertexCount; i++) {
            rig.vCenterNode[i] = 0; rig.vVxNode[i] = 1; rig.vVyNode[i] = 2; rig.vVzNode[i] = -1;
            rig.vUseCrossZ[i] = true;
            rig.vRestCrossLength[i] = 1;
            rig.vWeightX[i] = (i % 3 == 1) ? 1 : 0;
            rig.vWeightY[i] = (i % 3 == 2) ? 1 : 0;
            rig.vWeightZ[i] = 0;
            rig.vNormWeightZ[i] = 1;
        }
        float[] x = {2, 2, 1, 2};
        float[] y = {3, 4, 3, 3};
        float[] z = {4, 4, 4, 5};
        try (FeedbackRunner runner = new FeedbackRunner()) {
            float[] result = runner.run(rig, x, y, z, vertexCount);
            assertEquals(vertexCount * 6, result.length);
            int last = vertexCount - 1; // 69999 % 3 == 0 -> center node (2, 3, 4), normal (0, 0, 1)
            assertEquals(2f, result[last * 6], 2e-5f);
            assertEquals(3f, result[last * 6 + 1], 2e-5f);
            assertEquals(4f, result[last * 6 + 2], 2e-5f);
            assertEquals(0f, result[last * 6 + 3], 2e-5f);
            assertEquals(0f, result[last * 6 + 4], 2e-5f);
            assertEquals(1f, result[last * 6 + 5], 2e-5f);
            assertEquals(GL11.GL_NO_ERROR, GL11.glGetError(), "OpenGL error after 70k-vertex feedback readback");
        }
    }

    @Test void hiddenOpenGl31DirectSkinningShaderCompilesAndLinksWithSharedCore() throws Exception {
        if (!Boolean.getBoolean("tawami.propGpu")) {
            Assumptions.abort("Opt-in GPU test: rerun with -Dtawami.propGpu=true");
        }
        try (FeedbackRunner ignored = new FeedbackRunner()) {
            String vert;
            String frag;
            try (InputStream vIn = PropGpuFeedbackTest.class.getResourceAsStream("/assets/tawami/shaders/softbody_direct.vsh");
                 InputStream fIn = PropGpuFeedbackTest.class.getResourceAsStream("/assets/tawami/shaders/softbody_direct.fsh")) {
                assertNotNull(vIn, "Missing softbody_direct.vsh");
                assertNotNull(fIn, "Missing softbody_direct.fsh");
                vert = new String(vIn.readAllBytes(), StandardCharsets.UTF_8);
                frag = new String(fIn.readAllBytes(), StandardCharsets.UTF_8);
            }
            int directProgram = TransformFeedbackShaderLoader.compileGraphicsProgram(vert, frag);
            try {
                for (String attr : new String[]{"aRigWeights", "aRigNormals", "aRigOffsets", "aRigVz", "aUv0"}) {
                    assertTrue(GL20.glGetAttribLocation(directProgram, attr) >= 0, "Missing attr " + attr);
                }
                for (String uniform : new String[]{
                        "uPhysicsNodes2D", "uModelViewMat", "uProjMat",
                        "uSampler0", "uSampler2", "uColorModulator", "uLightUV", "uAlphaCutoff"}) {
                    assertTrue(GL20.glGetUniformLocation(directProgram, uniform) >= 0, "Missing uniform " + uniform);
                }
                assertEquals(GL11.GL_NO_ERROR, GL11.glGetError(), "OpenGL error compiling direct skinning shader");
            } finally {
                GL20.glDeleteProgram(directProgram);
            }
        }
    }

    private static FlexbodyContainer triangleRig() {
        FlexbodyContainer f = new FlexbodyContainer();
        f.allocateSkinningBuffers(3);
        for (int i = 0; i < 3; i++) {
            f.vCenterNode[i] = 0; f.vVxNode[i] = 1; f.vVyNode[i] = 2; f.vVzNode[i] = -1;
            f.vUseCrossZ[i] = true;
            f.vRestCrossLength[i] = 1;
            f.vWeightZ[i] = 0;
            f.vNormWeightZ[i] = 1;
        }
        f.vWeightX[0]=0; f.vWeightY[0]=0;
        f.vWeightX[1]=1; f.vWeightY[1]=0;
        f.vWeightX[2]=0; f.vWeightY[2]=1;
        return f;
    }

    private static final class FeedbackRunner implements AutoCloseable {
        private long window;
        private int program;
        private int vao;
        private boolean glfwInitialized;
        private boolean capabilitiesCreated;
        private final List<Integer> buffers = new ArrayList<>();
        private final List<Integer> textures = new ArrayList<>();

        FeedbackRunner() {
            try {
                if (!GLFW.glfwInit()) throw new IllegalStateException("glfwInit returned false");
                glfwInitialized = true;
                GLFW.glfwDefaultWindowHints();
                GLFW.glfwWindowHint(GLFW.GLFW_VISIBLE, GLFW.GLFW_FALSE);
                GLFW.glfwWindowHint(GLFW.GLFW_CONTEXT_VERSION_MAJOR, 3);
                GLFW.glfwWindowHint(GLFW.GLFW_CONTEXT_VERSION_MINOR, 2);
                GLFW.glfwWindowHint(GLFW.GLFW_OPENGL_PROFILE, GLFW.GLFW_OPENGL_CORE_PROFILE);
                window = GLFW.glfwCreateWindow(16, 16, "Tawami GPU acceptance", 0, 0);
                if (window == 0) throw new IllegalStateException("glfwCreateWindow returned null");
                GLFW.glfwMakeContextCurrent(window);
                GL.createCapabilities();
                capabilitiesCreated = true;
                if (!GL.getCapabilities().OpenGL32) throw new IllegalStateException("OpenGL 3.2 unavailable");
                String source;
                try (InputStream in = PropGpuFeedbackTest.class.getResourceAsStream(SHADER)) {
                    if (in == null) throw new IllegalStateException("Missing shader resource " + SHADER);
                    source = new String(in.readAllBytes(), StandardCharsets.UTF_8);
                }
                program = TransformFeedbackShaderLoader.compile(source);
                vao = GL30.glGenVertexArrays();
            } catch (Throwable e) {
                close();
                throw new IllegalStateException("Hidden OpenGL acceptance context unavailable or shader setup failed", e);
            }
        }

        float[] run(FlexbodyContainer f, float[] x, float[] y, float[] z, int count) {
            if (count > f.totalVertexCount) throw new IllegalArgumentException("count exceeds rig vertices");
            int nodes = Math.min(Math.min(x.length, y.length), z.length);
            if (inferRequiredNodes(f, count) > nodes) throw new IllegalArgumentException("Rig references nodes beyond supplied positions");
            if (nodes <= 0) throw new IllegalArgumentException("No node positions supplied");
            int[] nodeRefs = nodeReferences(f, count);
            for (int n : nodeRefs) if (n >= nodes) throw new IllegalArgumentException("Rig references node " + n + " but only " + nodes + " positions supplied");

            int stride = 13 * Float.BYTES;
            ByteBuffer rigData = MemoryUtil.memAlloc(Math.multiplyExact(count, stride));
            ByteBuffer nodeData = MemoryUtil.memAlloc(nodes * 16);
            ByteBuffer output = MemoryUtil.memAlloc(count * 24);
            try {
                for (int i=0;i<count;i++) {
                    boolean deform = f.vUseCrossZ[i] || f.vVzNode[i] >= 0;
                    rigData.putFloat(f.vWeightX[i]).putFloat(f.vWeightY[i]).putFloat(f.vWeightZ[i]).putFloat(f.vCenterNode[i]);
                    rigData.putFloat(f.vNormWeightX[i]).putFloat(f.vNormWeightY[i]).putFloat(f.vNormWeightZ[i]).putFloat(deform ? f.vVxNode[i] : -1);
                    rigData.putFloat(deform ? f.vRestCrossLength[i] : f.skinnedPosX[i]).putFloat(deform ? 0 : f.skinnedPosY[i]).putFloat(deform ? 0 : f.skinnedPosZ[i]).putFloat(deform ? f.vVyNode[i] : -1);
                    rigData.putFloat(f.vVzNode[i]);
                }
                for (int i=0;i<nodes;i++) nodeData.putFloat(x[i]).putFloat(y[i]).putFloat(z[i]).putFloat(0);
                rigData.flip(); nodeData.flip();
                int rigVbo = GL15.glGenBuffers(); buffers.add(rigVbo);
                GL30.glBindVertexArray(vao);
                GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, rigVbo);
                GL15.glBufferData(GL15.GL_ARRAY_BUFFER, rigData, GL15.GL_STATIC_DRAW);
                bindAttrib("aRigWeights", 4, stride, 0L);
                bindAttrib("aRigNormals", 4, stride, 16L);
                bindAttrib("aRigOffsets", 4, stride, 32L);
                bindAttrib("aRigVz", 1, stride, 48L);
                GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, 0);

                int nodeTex = stream(nodeData, GL30.GL_RGBA32F);
                int out = GL15.glGenBuffers(); buffers.add(out);
                GL15.glBindBuffer(GL30.GL_TRANSFORM_FEEDBACK_BUFFER, out);
                GL15.glBufferData(GL30.GL_TRANSFORM_FEEDBACK_BUFFER, (long)count*24, GL15.GL_STREAM_READ);
                GL15.glBindBuffer(GL30.GL_TRANSFORM_FEEDBACK_BUFFER, 0);
                GL20.glUseProgram(program);
                int nodeLoc = GL20.glGetUniformLocation(program, "uPhysicsNodes");
                if (nodeLoc < 0) throw new IllegalStateException("Missing shader uniform uPhysicsNodes");
                GL20.glUniform1i(nodeLoc, 0);
                GL13.glActiveTexture(GL13.GL_TEXTURE0);
                GL11.glBindTexture(GL31.GL_TEXTURE_BUFFER, nodeTex);
                GL30.glBindVertexArray(vao);
                GL30.glBindBufferBase(GL30.GL_TRANSFORM_FEEDBACK_BUFFER,0,out);
                GL11.glEnable(GL30.GL_RASTERIZER_DISCARD);
                GL30.glBeginTransformFeedback(GL11.GL_POINTS);
                GL11.glDrawArrays(GL11.GL_POINTS,0,count);
                GL30.glEndTransformFeedback();
                GL11.glDisable(GL30.GL_RASTERIZER_DISCARD);
                GL15.glBindBuffer(GL30.GL_TRANSFORM_FEEDBACK_BUFFER,out);
                output.clear();
                GL15.glGetBufferSubData(GL30.GL_TRANSFORM_FEEDBACK_BUFFER,0,output);
                output.position(0).limit(count * 24);
                if (GL11.glGetError()!=GL11.GL_NO_ERROR) throw new IllegalStateException("OpenGL error in transform feedback");
                FloatBuffer floats=output.asFloatBuffer(); float[] result=new float[count*6]; floats.get(result); return result;
            } finally {
                MemoryUtil.memFree(rigData); MemoryUtil.memFree(nodeData); MemoryUtil.memFree(output);
                GL13.glActiveTexture(GL13.GL_TEXTURE0); GL11.glBindTexture(GL31.GL_TEXTURE_BUFFER,0);
                GL30.glBindVertexArray(0); GL30.glBindBufferBase(GL30.GL_TRANSFORM_FEEDBACK_BUFFER,0,0); GL20.glUseProgram(0);
            }
        }

        private void bindAttrib(String name, int size, int stride, long offset) {
            int loc = GL20.glGetAttribLocation(program, name);
            if (loc < 0) throw new IllegalStateException("Missing shader attribute " + name);
            GL20.glEnableVertexAttribArray(loc);
            GL20.glVertexAttribPointer(loc, size, GL11.GL_FLOAT, false, stride, offset);
        }

        private static int inferRequiredNodes(FlexbodyContainer f,int count) { int max=0; int[] refs=nodeReferences(f,count); for(int v:refs) max=Math.max(max,v+1); return max; }
        private static int[] nodeReferences(FlexbodyContainer f,int count) { int[] a=new int[count*4]; for(int i=0;i<count;i++){a[i*4]=f.vCenterNode[i];a[i*4+1]=f.vVxNode[i];a[i*4+2]=f.vVyNode[i];a[i*4+3]=f.vVzNode[i];} return a; }
        private int stream(ByteBuffer data,int format) {
            int buffer=GL15.glGenBuffers(); buffers.add(buffer); GL15.glBindBuffer(GL31.GL_TEXTURE_BUFFER,buffer); GL15.glBufferData(GL31.GL_TEXTURE_BUFFER,data,GL15.GL_STATIC_DRAW);
            int texture=GL11.glGenTextures(); textures.add(texture); GL11.glBindTexture(GL31.GL_TEXTURE_BUFFER,texture); GL31.glTexBuffer(GL31.GL_TEXTURE_BUFFER,format,buffer); return texture;
        }
        public void close() {
            if(window!=0) { GLFW.glfwMakeContextCurrent(window); if(capabilitiesCreated) {
                for(int t:textures) GL11.glDeleteTextures(t); for(int b:buffers) GL15.glDeleteBuffers(b);
                if(vao!=0) GL30.glDeleteVertexArrays(vao); if(program!=0) GL20.glDeleteProgram(program);
                GL.setCapabilities(null);
                capabilitiesCreated=false;
            } GLFW.glfwDestroyWindow(window); window=0; }
            if(glfwInitialized) { GLFW.glfwTerminate(); glfwInitialized=false; }
        }
    }
}
