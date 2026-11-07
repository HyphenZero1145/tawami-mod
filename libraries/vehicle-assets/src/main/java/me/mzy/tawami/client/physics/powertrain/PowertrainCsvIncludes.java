// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.client.physics.powertrain;

import me.mzy.tawami.client.assets.AssetScanner;
import me.mzy.tawami.client.assets.ResolvedEntry;
import java.io.File;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.util.*;
import java.util.regex.Pattern;

/** Load-time table expansion from public JBeam include syntax; never evaluates code.
 * https://documentation.beamng.com/modding/vehicle/intro_jbeam/jbeamsyntax/#include-modifier
 * Only a complete literal include of a local CSV is supported, not XLSX or expressions.
 */
public final class PowertrainCsvIncludes {
    private PowertrainCsvIncludes() {}
    private static final int MAX_BYTES=1024*1024;
    private static final Pattern INCLUDE=Pattern.compile("\\$=\\s*include\\s*\\(\\s*(['\"])([^'\"]+)\\1\\s*\\)\\s*");
    @FunctionalInterface public interface Reader { byte[] read(String path) throws IOException; }

    public static List<Map<String,Object>> resolve(List<Map<String,Object>> parts, List<File> roots) {
        Map<String,Map<String,ResolvedEntry>> namespaces=new HashMap<>();
        return resolve(parts,path -> {
            String namespace=path.split("/")[1];
            Map<String,ResolvedEntry> entries=namespaces.computeIfAbsent(namespace,key -> {
                var found=new HashMap<String,ResolvedEntry>();
                for(var entry:AssetScanner.INSTANCE.scan(roots,key).entries()) found.put(entry.logicalPath(),entry);
                return found;
            });
            var entry=entries.get(path.toLowerCase(Locale.ROOT));
            if(entry==null) throw new IOException("asset not found");
            try(var in=entry.open()) { return in.readNBytes(MAX_BYTES+1); }
        });
    }

    public static List<Map<String,Object>> resolve(List<Map<String,Object>> parts, Reader reader) {
        var cache=new HashMap<String,Object>();
        var result=new ArrayList<Map<String,Object>>();
        for(var part:parts) result.add(resolveMap(part,reader,cache));
        return List.copyOf(result);
    }

    private static Map<String,Object> resolveMap(Map<?,?> map,Reader reader,Map<String,Object> cache) {
        var result=new LinkedHashMap<String,Object>();
        map.forEach((key,value)->result.put(String.valueOf(key),resolveValue(value,reader,cache)));
        return Collections.unmodifiableMap(result);
    }
    private static Object resolveValue(Object value,Reader reader,Map<String,Object> cache) {
        if(value instanceof Map<?,?> map) return resolveMap(map,reader,cache);
        if(value instanceof List<?> list) return list.stream().map(v->resolveValue(v,reader,cache)).toList();
        if(!(value instanceof String text)) return value;
        var match=INCLUDE.matcher(text);
        if(!match.matches()) return value;
        String path=match.group(2);
        if(cache.containsKey(path)) return cache.get(path);
        Object resolved=value;
        try {
            if(!path.startsWith("vehicles/") || !path.toLowerCase(Locale.ROOT).endsWith(".csv")
                    || path.contains("\\") || path.contains(":") || path.split("/",-1).length<3
                    || Arrays.stream(path.split("/",-1)).anyMatch(p->p.isEmpty()||p.equals(".")||p.equals("..")))
                throw new IOException("requires a canonical vehicles/<namespace>/...csv path");
            resolved=parse(reader.read(path));
        } catch(IOException|IllegalArgumentException failure) {
            // Preserve the authored expression: required core inputs still fail validation.
            System.err.println("[powertrain] CSV include '"+path+"' rejected: "+failure.getMessage());
        }
        cache.put(path,resolved);
        return resolved;
    }

    static List<List<Object>> parse(byte[] bytes) throws IOException {
        if(bytes.length>MAX_BYTES) throw new IOException("CSV exceeds 1 MiB");
        String text=StandardCharsets.UTF_8.newDecoder().decode(ByteBuffer.wrap(bytes)).toString();
        if(text.startsWith("\uFEFF"))text=text.substring(1);
        var rows=new ArrayList<List<Object>>();
        int width=-1;
        for(String line:text.split("\\R")) {
            if(line.isBlank())continue;
            var cells=cells(line);
            if(width<0)width=cells.size();
            if(width<1||width>64||cells.size()!=width||rows.size()>=10000)throw new IOException("invalid CSV dimensions");
            var row=new ArrayList<Object>();
            for(String cell:cells) {
                if(rows.isEmpty()) {
                    if(cell.isBlank())throw new IOException("empty CSV header");
                    row.add(cell);
                } else {
                    double number;
                    try {number=Double.parseDouble(cell);}catch(NumberFormatException e){throw new IOException("non-numeric CSV data");}
                    if(!Double.isFinite(number))throw new IOException("nonfinite CSV data");
                    row.add(number);
                }
            }
            rows.add(List.copyOf(row));
        }
        if(rows.size()<2)throw new IOException("CSV needs a header and data");
        return List.copyOf(rows);
    }

    private static List<String> cells(String line) throws IOException {
        var cells=new ArrayList<String>();
        int i=0;
        while(true) {
            var cell=new StringBuilder();
            while(i<line.length()&&Character.isWhitespace(line.charAt(i)))i++;
            if(i<line.length()&&line.charAt(i)=='"') {
                i++;boolean closed=false;
                while(i<line.length()) {
                    char c=line.charAt(i++);
                    if(c=='"') {
                        if(i<line.length()&&line.charAt(i)=='"'){cell.append('"');i++;}
                        else {closed=true;break;}
                    } else cell.append(c);
                }
                if(!closed)throw new IOException("unclosed CSV quote");
                while(i<line.length()&&Character.isWhitespace(line.charAt(i)))i++;
                if(i<line.length()&&line.charAt(i)!=',')throw new IOException("invalid text after CSV quote");
            } else {
                while(i<line.length()&&line.charAt(i)!=',') {
                    char c=line.charAt(i++);if(c=='"')throw new IOException("invalid CSV quote");cell.append(c);
                }
            }
            cells.add(cell.toString().trim());
            if(i==line.length())break;
            i++;
        }
        return cells;
    }
}
