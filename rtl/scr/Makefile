all: gen_reg gen_dma_core gen_dma_csr gen_dma_top

gen_reg:
	python ../../bin/gen_reg.py ../../doc/dma_reg.xlsx -o ../src/

gen_dma_core:
	python ../../bin/autowire/autowire.py -i ./vcn_dma_core.yaml -b ../../bin/autowire/bundle.yaml -o ../src/ 

gen_dma_csr:
	python ../../bin/autowire/autowire.py -i ./vcn_dma_csr.yaml -b ../../bin/autowire/bundle.yaml -o ../src/ 

gen_dma_top:
	python ../../bin/autowire/autowire.py -i ./vcn_dma_top.yaml -b ../../bin/autowire/bundle.yaml -o ../src/ 


