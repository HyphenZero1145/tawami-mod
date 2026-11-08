// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.assets.jbeam.powertrain;

import org.junit.jupiter.api.Test;
import java.nio.charset.StandardCharsets;
import java.util.List;
import static org.junit.jupiter.api.Assertions.*;

class PowertrainCsvIncludesParseTest {
    @Test void malformedCsvIsRejectedRatherThanTruncatedOrDefaulted() throws Exception {
        for(String text:List.of("rpm,torque\n0,1,2", "rpm,torque\n0,NaN", "rpm,torque\n0,Infinity", "rpm,torque\n0,", "rpm,torque\n\"0,1", "rpm,torque\n\"0\"oops,1", "rpm,torque"))
            assertThrows(java.io.IOException.class,()->PowertrainCsvIncludes.parse(text.getBytes(StandardCharsets.UTF_8)),text);
        assertThrows(java.io.IOException.class,()->PowertrainCsvIncludes.parse(new byte[1024*1024+1]));
        assertThrows(java.io.IOException.class,()->PowertrainCsvIncludes.parse(new byte[]{(byte)0xff}));
        assertEquals("a,b",PowertrainCsvIncludes.parse("\"a,b\",\"c\"\"d\"\n0,1".getBytes(StandardCharsets.UTF_8)).getFirst().getFirst());
    }
}
